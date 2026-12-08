#include "control/servo_comp.hpp"

#include <algorithm>
#include <cmath>

#include "link_proto.h"

namespace rcws {

namespace {
constexpr double kPi = 3.14159265358979323846;
constexpr double kCpr = LINK_COUNTS_PER_REV / (2.0 * kPi);   // counts per rad
}  // namespace

double goal_to_rad(double counts, double sign) { return (counts - double(LINK_SERVO_CENTER)) * sign / kCpr; }

CompOut compute_comp(const CompIn& c) {
  CompOut o;
  o.v_target = c.rel_d + c.g_d;                                   // camera sees target - gimbal
  const double h = std::clamp(c.horizon_s, 0.0, 0.25);            // never extrapolate further
  const double target_use = c.rel + c.g_ref + c.extrap * o.v_target * h;
  o.err = target_use - c.goal_arr;
  o.rate = c.ff * o.v_target;
  return o;
}

void RelayTune::start(int64_t t_ns) {
  active_ = true;
  dir_ = 0;
  t0_ = t_last_valid_ = t_ns;
  have_prev_ = false;
  cross_.clear();
  e_.clear();
  g_.clear();
  pipe_sum_ = 0;
  pipe_n_ = 0;
  r_ = RelayResult{};
}

void RelayTune::add_goal(int64_t t_ns, double g) {
  if (!active_) return;
  if (!g_.empty() && t_ns <= g_.back().first) return;
  g_.emplace_back(t_ns, g);
}

void RelayTune::abort(const std::string& why) {
  if (!active_) return;
  active_ = false;
  r_ = RelayResult{};
  r_.why = why;
}

int RelayTune::frame(int64_t t_cap, bool valid, double e, double pipe_s, int64_t now) {
  if (!active_) return 0;
  if ((now - t0_) * 1e-9 > c_.timeout_s) { abort("timeout: no steady oscillation (hold the target still, in view)"); return 0; }
  if (!valid) {
    if ((now - t_last_valid_) * 1e-9 > c_.lost_s) { abort("target lost"); return 0; }
    return dir_ ? dir_ : 1;
  }
  t_last_valid_ = now;
  if (std::abs(e) > c_.max_err) { abort("error too large: centre the target first"); return 0; }
  pipe_sum_ += pipe_s;
  pipe_n_++;
  if (dir_ == 0) dir_ = e >= 0 ? 1 : -1;            // first move toward the target
  // relay with hysteresis: moving right (+1) makes e fall; switch once it is below -h
  if (dir_ > 0 && e < -c_.hyst) dir_ = -1;
  else if (dir_ < 0 && e > c_.hyst) dir_ = 1;
  if (have_prev_ && t_cap > t_prev_) {
    if (e_prev_ > 0 && e <= 0) {                      // downward zero crossing, interpolated
      const double f = e_prev_ / (e_prev_ - e);
      cross_.push_back(t_prev_ + int64_t(f * double(t_cap - t_prev_)));
    }
  }
  if (!have_prev_ || t_cap > t_prev_) {
    have_prev_ = true;
    t_prev_ = t_cap;
    e_prev_ = e;
    e_.emplace_back(t_cap, e);
  }
  if (int(cross_.size()) >= c_.cycles + 2) { finish(); return 0; }
  return dir_;
}

void RelayTune::finish() {
  active_ = false;
  RelayResult r;
  // periods from the second crossing on (the first half cycle starts from rest)
  const int64_t ta = cross_[1], tb = cross_.back();
  const int n = int(cross_.size()) - 2;
  r.period_s = (tb - ta) * 1e-9 / n;
  r.tau_s = (r.period_s - 4.0 * c_.hyst / c_.rate) / 4.0;
  double lo = 1e9, hi = -1e9;
  for (const auto& [t, e] : e_)
    if (t >= ta && t <= tb) { lo = std::min(lo, e); hi = std::max(hi, e); }
  r.amp = 0.5 * (hi - lo);
  r.pipe_s = pipe_n_ ? pipe_sum_ / pipe_n_ : 0;
  if (!(r.tau_s > 0.005 && r.tau_s < 0.5)) {
    r.why = "delay out of range (" + std::to_string(int(r.tau_s * 1000)) + " ms)";
    r_ = r;
    return;
  }
  // goal -> image lag and scale: for a still target e(t) = c - scale * g(t - lag)
  auto g_at = [&](int64_t t, double* g) {
    if (g_.size() < 2 || t < g_.front().first || t > g_.back().first) return false;
    auto it = std::lower_bound(g_.begin(), g_.end(), t, [](const auto& p, int64_t v) { return p.first < v; });
    if (it == g_.begin()) { *g = it->second; return true; }
    const auto& b = *it;
    const auto& a = *(it - 1);
    const double f = double(t - a.first) / double(std::max<int64_t>(1, b.first - a.first));
    *g = a.second + f * (b.second - a.second);
    return true;
  };
  double best_r2 = -1, best_lag = 0, best_scale = 0;
  for (int ms = 0; ms <= 200; ms += 5) {
    double sx = 0, sy = 0, sxx = 0, syy = 0, sxy = 0;
    int m = 0;
    for (const auto& [t, e] : e_) {
      if (t < ta) continue;
      double g;
      if (!g_at(t - int64_t(ms) * 1000000, &g)) continue;
      sx += g; sy += e; sxx += g * g; syy += e * e; sxy += g * e;
      m++;
    }
    if (m < 10) continue;
    const double vx = sxx - sx * sx / m, vy = syy - sy * sy / m, cxy = sxy - sx * sy / m;
    if (vx <= 0 || vy <= 0) continue;
    const double r2 = cxy * cxy / (vx * vy);
    if (r2 > best_r2) { best_r2 = r2; best_lag = ms * 1e-3; best_scale = -cxy / vx; }
  }
  r.lag_s = best_lag;
  r.scale = best_scale;
  r.r2 = std::max(0.0, best_r2);
  const double margin = kPi / 2 - c_.pm_deg * kPi / 180;   // K * tau for this phase margin
  r.k_off = std::min(c_.k_max, margin / r.tau_s);
  // With compensation the same K tracks with about half the lag (closed-loop simulation, tools/sim):
  // a higher K mainly adds overshoot when the target stops, because the target rate is only known
  // tau late. Keep the same K so on/off is a fair comparison; cap it if the scale fit shows a leak.
  const double leak = std::max(std::abs(1.0 - r.scale), 0.1);  // residual delayed loop after compensation
  r.k_on = std::min(r.k_off, margin / (leak * r.tau_s));
  r.ok = true;
  r_ = r;
}

void TargetRate::add(int64_t t_ns, double abs_rad) {
  if (n_ > 0) {
    const int last = (head_ + kCap - 1) % kCap;
    if (t_ns <= t_[last]) return;                       // same capture time twice
    if ((t_ns - t_[last]) * 1e-9 > win_) n_ = 0;        // gap: start over
  }
  t_[head_] = t_ns;
  x_[head_] = abs_rad;
  head_ = (head_ + 1) % kCap;
  n_ = std::min(n_ + 1, kCap);
}

bool TargetRate::rate(double* r) const {
  if (n_ < min_n_) return false;
  const int newest = (head_ + kCap - 1) % kCap;
  const int64_t t_end = t_[newest];
  double st = 0, sx = 0, stt = 0, stx = 0;
  int m = 0;
  for (int k = 0; k < n_; ++k) {
    const int i = (head_ + kCap - 1 - k) % kCap;
    const double dt = (t_[i] - t_end) * 1e-9;
    if (-dt > win_) break;
    st += dt; sx += x_[i]; stt += dt * dt; stx += dt * x_[i];
    ++m;
  }
  if (m < min_n_) return false;
  const double den = stt - st * st / m;
  if (den <= 1e-9) return false;
  *r = (stx - st * sx / m) / den;
  return true;
}

void AbsTrack::update(int64_t t_ns, double z, double alpha, double beta) {
  if (!init_) { init_ = true; t_ = t_ns; x_ = z; v_ = 0; return; }
  const double dt = (t_ns - t_) * 1e-9;
  if (dt <= 0) return;
  if (dt > 0.5) { t_ = t_ns; x_ = z; v_ = 0; return; }   // long gap: restart, old rate is meaningless
  const double xp = x_ + v_ * dt;
  const double r = z - xp;
  x_ = xp + alpha * r;
  v_ += beta / dt * r;
  t_ = t_ns;
}

double AbsTrack::rate(int64_t now_ns, double v_db, double v_max, double max_age_s) const {
  if (!init_ || (now_ns - t_) * 1e-9 > max_age_s || std::abs(v_) < v_db) return 0.0;
  return std::clamp(v_, -v_max, v_max);
}

double AbsTrack::at(int64_t t_ns, double v_db, double v_max, double max_age_s, double max_h_s) const {
  const double h = std::clamp((t_ns - t_) * 1e-9, 0.0, max_h_s);
  return x_ + rate(t_ns, v_db, v_max, max_age_s) * h;
}

void LatencySched::update(double pipe_s) {
  if (!(pipe_s > 0 && pipe_s < 1.0)) return;
  if (!have_) { ema_ = pipe_s; have_ = true; }
  else ema_ += 0.05 * (pipe_s - ema_);
  if (ref_ == 0 && have_) ref_ = ema_ + rest_;
}

double LatencySched::factor() const {
  if (!have_ || ref_ <= 0) return 1.0;
  return std::clamp(ref_ / (ema_ + rest_), 0.5, 1.0);
}

}  // namespace rcws
