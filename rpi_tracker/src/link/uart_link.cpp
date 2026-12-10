#include "link/uart_link.hpp"

#include <fcntl.h>
#include <poll.h>
#include <sys/ioctl.h>
#include <termios.h>
#include <unistd.h>

#include <algorithm>
#include <cerrno>
#include <cmath>
#include <cstring>

#include "common/clock.hpp"

namespace rcws {

namespace {
int16_t sat16(double v, double lim) {
  v = std::clamp(v, -lim, lim);
  return int16_t(std::lround(v));
}
speed_t baud_const(int b) {
  switch (b) {
    case 9600: return B9600;
    case 57600: return B57600;
    case 115200: return B115200;
    case 230400: return B230400;
    case 460800: return B460800;
    case 921600: return B921600;
    case 1000000: return B1000000;
    default: return 0;
  }
}
}  // namespace

LinkAim_t make_link_aim(const AimOut& a, uint8_t seq, uint8_t flags, double lead_s) {
  LinkAim_t f{};
  f.seq = seq;
  f.flags = flags;
  f.mode = uint8_t(a.mode);
  if (a.mode == AimMode::HOLD) return f;   // zero error / rate: the STM32 brakes and holds
  const double dt = std::clamp(lead_s, 0.0, 0.1);
  const double psi = a.psi + a.psi_d * dt;      // +right
  const double th = a.theta + a.theta_d * dt;   // +up
  const double lim = 16.0 * 700;                // VISION_ERR_LIMIT in protocol.h (+-61.5 deg)
  f.err_pan = sat16(psi * kCountsPerRad * LINK_ERR_SCALE, lim);
  f.err_tilt = sat16(th * kCountsPerRad * LINK_ERR_SCALE, lim);
  f.rate_pan = sat16(a.psi_d * kCountsPerRad, 17000);
  f.rate_tilt = sat16(a.theta_d * kCountsPerRad, 17000);
  return f;
}

bool UartLink::open(const std::string& dev, int baud, std::string* err) {
  const speed_t sp = baud_const(baud);
  if (!sp) { *err = "unsupported baud " + std::to_string(baud); return false; }
  fd_ = ::open(dev.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK | O_CLOEXEC);
  if (fd_ < 0) {
    *err = dev + ": " + std::strerror(errno) +
           (errno == EACCES ? " (add the user to group dialout)" : errno == ENOENT ? " (enable_uart=1 / dtparam=uart0=on in /boot/firmware/config.txt)" : "");
    return false;
  }
  termios t{};
  if (tcgetattr(fd_, &t) != 0) { *err = std::string("tcgetattr: ") + std::strerror(errno); close(); return false; }
  cfmakeraw(&t);
  t.c_cflag &= ~(CSTOPB | PARENB | CRTSCTS);
  t.c_cflag |= CLOCAL | CREAD | CS8;
  t.c_cc[VMIN] = 0;
  t.c_cc[VTIME] = 0;
  cfsetispeed(&t, sp);
  cfsetospeed(&t, sp);
  if (tcsetattr(fd_, TCSANOW, &t) != 0) { *err = std::string("tcsetattr: ") + std::strerror(errno); close(); return false; }
  tcflush(fd_, TCIOFLUSH);
  stop_ = false;
  rx_ = std::thread([this] { rx_loop(); });
  return true;
}

void UartLink::close() {
  stop_ = true;
  if (rx_.joinable()) rx_.join();
  if (fd_ >= 0) { ::close(fd_); fd_ = -1; }
}

void UartLink::send(const LinkAim_t& a, const LinkGain_t* g) {
  if (fd_ < 0) return;
  int queued = 0;
  if (ioctl(fd_, TIOCOUTQ, &queued) == 0 && queued > int(LINK_FRAME_LEN)) {
    tcflush(fd_, TCOFLUSH);   // stale aims behind a stalled line: drop them, the newest goes next
    flushes_++;
  }
  uint8_t b[2 * LINK_FRAME_LEN];
  Link_EncodeAim(b, &a);
  size_t len = LINK_FRAME_LEN;
  if (g) {
    Link_EncodeGain(b + LINK_FRAME_LEN, g);
    len += LINK_FRAME_LEN;
  }
  const ssize_t n = ::write(fd_, b, len);
  if (n == ssize_t(len)) sent_++;
  else werr_++;   // partial frame: the STM32 frame finder discards it (CRC)
}

LinkStatusView UartLink::status() const {
  std::lock_guard<std::mutex> lk(mu_);
  return st_;
}

bool UartLink::goal_at(int64_t t, double* pan, double* tilt, double* pan_cps, double* tilt_cps) const {
  std::lock_guard<std::mutex> lk(mu_);
  if (hist_n_ < 2) return false;
  const size_t N = hist_.size();
  auto at = [&](size_t k) -> const GoalSample& { return hist_[(hist_head_ + N - hist_n_ + k) % N]; };   // k = 0 oldest
  if (t < at(0).t) return false;
  size_t i = hist_n_ - 1;                       // newest sample with time <= t
  while (i > 0 && at(i).t > t) --i;
  const GoalSample& a = at(i == hist_n_ - 1 ? i - 1 : i);
  const GoalSample& b = at(i == hist_n_ - 1 ? i : i + 1);
  const double span = double(std::max<int64_t>(1, b.t - a.t));
  if (i == hist_n_ - 1 && t - b.t > 100000000) t = b.t + 100000000;   // extrapolate at most 0.1 s
  const double f = double(t - a.t) / span;
  *pan = a.pan + f * (b.pan - a.pan);
  *tilt = a.tilt + f * (b.tilt - a.tilt);
  if (pan_cps) *pan_cps = (b.pan - a.pan) / (span * 1e-9);
  if (tilt_cps) *tilt_cps = (b.tilt - a.tilt) / (span * 1e-9);
  return true;
}

bool UartLink::pos_at(int64_t t, int axis, double* count) const {
  std::lock_guard<std::mutex> lk(mu_);
  if (axis < 0 || axis > 1 || pos_n_[axis] < 2) return false;
  const auto& h = pos_[axis];
  const size_t N = h.size(), n = pos_n_[axis];
  auto at = [&](size_t k) -> const PosSample& { return h[(pos_head_[axis] + N - n + k) % N]; };   // k = 0 oldest
  const PosSample& newest = at(n - 1);
  if (t < at(0).t || t - newest.t > 15000000 || now_ns() - newest.t > 100000000) return false;
  if (t >= newest.t) { *count = newest.c; return true; }   // hold the newest (no extrapolation)
  size_t i = n - 1;
  while (i > 0 && at(i).t > t) --i;
  const PosSample& a = at(i);
  const PosSample& b = at(i + 1);
  const double f = double(t - a.t) / double(std::max<int64_t>(1, b.t - a.t));
  *count = a.c + f * (b.c - a.c);
  return true;
}

UartLink::S2View UartLink::s2_last() const {
  std::lock_guard<std::mutex> lk(mu_);
  return s2_;
}

void UartLink::send_s2cmd(uint8_t cmd) {
  if (fd_ < 0) return;
  LinkS2Cmd_t c{uint8_t(s2_seq_++), cmd};
  uint8_t b[LINK_FRAME_LEN];
  Link_EncodeS2Cmd(b, &c);
  // twice: a lost command frame is not repeated otherwise (the STM32 applies it idempotently)
  for (int k = 0; k < 2; ++k) {
    const ssize_t n = ::write(fd_, b, LINK_FRAME_LEN);
    if (n == ssize_t(LINK_FRAME_LEN)) sent_++;
    else werr_++;
  }
}

UartLink::PosView UartLink::pos_last() const {
  std::lock_guard<std::mutex> lk(mu_);
  return pos_last_;
}

std::vector<UartLink::GoalPoint> UartLink::goals_since(int64_t t_ns) const {
  std::lock_guard<std::mutex> lk(mu_);
  std::vector<GoalPoint> v;
  const size_t N = hist_.size();
  for (size_t k = 0; k < hist_n_; ++k) {
    const GoalSample& g = hist_[(hist_head_ + N - hist_n_ + k) % N];
    if (g.t > t_ns) v.push_back({g.t, g.pan, g.tilt});
  }
  return v;
}

void UartLink::rx_loop() {
  LinkParser_t p;
  Link_ParserInit(&p, LINK_SYNC1_UP);
  uint8_t buf[256], f[LINK_FRAME_LEN];
  while (!stop_) {
    pollfd pf{fd_, POLLIN, 0};
    if (poll(&pf, 1, 50) <= 0) continue;
    const ssize_t n = ::read(fd_, buf, sizeof buf);
    if (n <= 0) continue;
    for (ssize_t i = 0; i < n; ++i) {
      if (!Link_ParseByte(&p, buf[i], f)) continue;
      LinkS2_t s2f;
      LinkS2Legs_t lg;
      if (Link_DecodeS2(f, &s2f)) {
        std::lock_guard<std::mutex> lk(mu_);
        s2_.valid = true;
        s2_.t_rx = now_ns();
        s2_.s = s2f;
        continue;
      }
      if (Link_DecodeS2Legs(f, &lg)) {
        std::lock_guard<std::mutex> lk(mu_);
        s2_.legs_valid = true;
        s2_.t_legs = now_ns();
        s2_.legs = lg;
        continue;
      }
      LinkPos_t ps;
      if (Link_DecodePos(f, &ps)) {
        // sample time = arrival - frame/USB lag - age carried in the frame (READ left the STM32)
        const int64_t t_rx = now_ns();
        std::lock_guard<std::mutex> lk(mu_);
        const uint16_t c[2] = {ps.pan_pos, ps.tilt_pos}, age[2] = {ps.pan_age, ps.tilt_age};
        for (int a = 0; a < 2; ++a) {
          const int64_t ts = t_rx - kStatusLagNs - int64_t(age[a]) * 100000;
          const size_t N = pos_[a].size();
          if (pos_n_[a] && pos_[a][(pos_head_[a] + N - 1) % N].t >= ts - 500000) continue;   // same sample again
          pos_[a][pos_head_[a]] = PosSample{ts, double(c[a])};
          pos_head_[a] = (pos_head_[a] + 1) % N;
          pos_n_[a] = std::min(pos_n_[a] + 1, N);
        }
        pos_last_.valid = true;
        pos_last_.t_rx = t_rx;
        pos_last_.p = ps;
        pos_last_.frames++;
        continue;
      }
      LinkStatus_t s;
      if (!Link_DecodeStatus(f, &s)) continue;
      std::lock_guard<std::mutex> lk(mu_);
      st_.valid = true;
      st_.t_ns = now_ns();
      hist_[hist_head_] = GoalSample{st_.t_ns - kStatusLagNs, double(s.pan_goal), double(s.tilt_goal)};
      hist_head_ = (hist_head_ + 1) % hist_.size();
      hist_n_ = std::min(hist_n_ + 1, hist_.size());
      st_.s = s;
      st_.frames = p.frames;
      st_.crc_err = p.crc_err;
    }
  }
}

}  // namespace rcws
