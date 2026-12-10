// RPi -> STM32 link (U1): packet v2 over the team UART wiring (Pi GPIO14 TXD -> STM32 PC7,
// GPIO15 RXD <- PC6, 115200 8N1). Frame layout: stm32_controller/include/link_proto.h (shared C source).
//
// Downlink: one AIM frame per processed camera frame, written straight from the vision thread
// (non-blocking, 16 B = 1.4 ms on the wire). Latest frame wins: if the kernel TX queue still holds
// more than one older frame (the line stalled), it is flushed instead of sending stale aims.
// Uplink: a reader thread decodes the 50 Hz STATUS frames; the latest one is read with status().
// No heartbeat is needed: a silent vision thread means stale aims, so the STM32 watchdog holding
// the gimbal after 0.5 s is the intended behaviour.
#pragma once
#include <array>
#include <atomic>
#include <cstdint>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include "link_proto.h"
#include "perception/aim.hpp"

namespace rcws {

// AimOut -> AIM frame. lead_s: extra prediction beyond aim.t (aim.psi is already the estimate at
// processing time); clamped to [0, 0.1] s. HOLD sends zero error and zero rate.
LinkAim_t make_link_aim(const AimOut& a, uint8_t seq, uint8_t flags, double lead_s);

// angle conversions shared with the tests
constexpr double kCountsPerRad = LINK_COUNTS_PER_REV / (2.0 * 3.14159265358979323846);

struct LinkStatusView {
  bool valid = false;        // at least one STATUS frame received
  int64_t t_ns = 0;          // CLOCK_MONOTONIC of the last frame
  LinkStatus_t s{};
  uint32_t frames = 0, crc_err = 0;
};

class UartLink {
 public:
  ~UartLink() { close(); }
  bool open(const std::string& dev, int baud, std::string* err);
  void close();
  bool is_open() const { return fd_ >= 0; }

  // vision thread
  // AIM frame, optionally followed by a GAIN frame in the same write (one write: the stale-queue
  // flush below never drops the gain frame alone).
  void send(const LinkAim_t& a, const LinkGain_t* g = nullptr);
  LinkStatusView status() const;
  // Goal positions reported by STATUS (50 Hz), kept 1.3 s. Linear interpolation at t; up to 0.1 s past
  // the newest sample it extrapolates with the last rate. rate_* = count/s around t. false = no data.
  bool goal_at(int64_t t_ns, double* pan, double* tilt, double* pan_cps = nullptr, double* tilt_cps = nullptr) const;
  // STATUS frames are stamped on receipt; the STM32 sampled the goals about this much earlier
  // (16 B at 115200 = 1.4 ms on the wire + main-loop jitter).
  static constexpr int64_t kStatusLagNs = 2000000;
  // Goal samples (t, pan, tilt counts) newer than t_ns, oldest first (relay identification).
  struct GoalPoint { int64_t t; double pan, tilt; };
  std::vector<GoalPoint> goals_since(int64_t t_ns) const;

  // Measured servo position (uplink POS frames, firmware 12-09+): axis 0 Pan, 1 Tilt, servo count at
  // CLOCK_MONOTONIC t (interpolated; at most 15 ms beyond the newest sample). False when the
  // firmware sends none or the data is older than 100 ms.
  bool pos_at(int64_t t_ns, int axis, double* count) const;
  struct PosView { bool valid = false; int64_t t_rx = 0; LinkPos_t p{}; uint32_t frames = 0; };
  PosView pos_last() const;

  // Stage 2 (rcws5 firmware, 12-10): state 10 Hz + legs 2 Hz; command levelling on / off / restart
  struct S2View { bool valid = false; int64_t t_rx = 0; LinkS2_t s{}; bool legs_valid = false; int64_t t_legs = 0; LinkS2Legs_t legs{}; };
  S2View s2_last() const;
  void send_s2cmd(uint8_t cmd);

  uint64_t sent() const { return sent_.load(); }
  uint64_t write_errors() const { return werr_.load(); }
  uint64_t stale_flushes() const { return flushes_.load(); }

 private:
  void rx_loop();
  int fd_ = -1;
  std::thread rx_;
  std::atomic<bool> stop_{false};
  std::atomic<uint64_t> sent_{0}, werr_{0}, flushes_{0};
  mutable std::mutex mu_;
  LinkStatusView st_;
  struct GoalSample { int64_t t; double pan, tilt; };
  std::array<GoalSample, 64> hist_{};
  size_t hist_n_ = 0, hist_head_ = 0;   // ring: newest at hist_head_ - 1
  struct PosSample { int64_t t; double c; };
  std::array<std::array<PosSample, 64>, 2> pos_{};
  size_t pos_n_[2] = {0, 0}, pos_head_[2] = {0, 0};
  PosView pos_last_;
  S2View s2_;
  std::atomic<uint8_t> s2_seq_{0};
};

}  // namespace rcws
