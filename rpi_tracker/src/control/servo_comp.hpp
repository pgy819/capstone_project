// Delay compensation and loop identification for the camera -> STM32 servo loop (Stage 1).
//
// The camera loop sees the target ~60-100 ms late (exposure, NPU, UART). With a pure camera
// feedback the STM32 keeps integrating an error the gimbal has already removed, which is what makes
// it run past a target that stopped, and it caps the usable loop speed at K < (pi/2 - PM) / tau.
// Three ways to get the most out of that structure without changing it:
//   1. compute_comp: Smith-type self-motion compensation. The STATUS uplink already reports the goal
//      positions; target = camera angle + gimbal angle at the capture time, error = target predicted
//      to the arrival time - goal at the arrival time (the STM32 removes its own motion after that).
//   2. the same estimate gives the absolute target rate -> feed-forward (LINK_F_RATE_FF).
//   3. RelayTune: relay feedback on the real loop (Astrom-Hagglund). With an integrating plant the
//      limit cycle period is 4 tau + 4 h / r, so the loop delay is measured in a few seconds, and the
//      goal -> image lag and scale (sign check for 1.) come out of the same data.
//   LatencySched keeps K * tau constant when the vision latency changes (constant phase margin).
// Pure C++, no OpenCV: unit-tested in tests/test_servo_comp.cpp.
#pragma once
#include <cstdint>
#include <string>
#include <vector>

namespace los {

// goal counts (STATUS) -> gimbal angle [rad], +right / +up. STM32: DIR_PAN +1 (goal up = right),
// DIR_TILT +1 with the tilt error negated (goal up = camera down).
struct GimbalSigns {
  double pan = +1.0, tilt = -1.0;
};
double goal_to_rad(double counts, double sign);   // (counts - 2048) * sign / counts-per-rad

struct CompIn {
  double rel = 0, rel_d = 0;      // target relative to the camera axis at t_ref [rad], its rate (gimbal-fixed estimator)
  double g_ref = 0, g_d = 0;      // physical gimbal angle / rate at t_ref (goal history at t_ref - servo lag)
  double goal_arr = 0;            // goal angle when this frame reaches the STM32
  double horizon_s = 0;           // t_use - t_ref, t_use = arrival + servo lag + lead
  double extrap = 1.0;            // share of the target rate used to extrapolate (PREDICT: decays)
  double ff = 0.0;                // share of the target rate sent as feed-forward
};
struct CompOut {
  double err = 0;                 // target(t_use) - goal(arrival) [rad]
  double rate = 0;                // feed-forward target rate [rad/s]
  double v_target = 0;            // absolute target rate estimate [rad/s]
};
CompOut compute_comp(const CompIn& c);

struct RelayCfg {
  double rate = 12.0 * 3.14159265358979 / 180;   // relay output: gimbal rate [rad/s]
  double hyst = 0.25 * 3.14159265358979 / 180;   // relay hysteresis on the camera error [rad]
  int cycles = 4;                 // periods averaged (after the first)
  double timeout_s = 7.0;
  double max_err = 10.0 * 3.14159265358979 / 180;
  double lost_s = 0.4;
  double pm_deg = 60.0;           // phase margin the recommended K keeps (50 deg overshot a stopping target in simulation)
  double k_max = 12.0;            // [1/s]
};

struct RelayResult {
  bool ok = false;
  std::string why;                // failure reason
  double period_s = 0, tau_s = 0; // limit cycle period, loop delay
  double amp = 0;                 // half peak-to-peak camera error [rad]
  double lag_s = 0;               // goal -> image lag (servo response + timestamp offset)
  double scale = 0, r2 = 0;       // camera angle per gimbal angle (should be ~1, > 0) and fit quality
  double pipe_s = 0;              // mean vision latency (capture -> send) during the test
  double k_off = 0, k_on = 0;     // recommended K without / with compensation [1/s]
  bool comp_ok() const { return ok && scale > 0.7 && scale < 1.3 && r2 > 0.8; }
};

// One axis. Hold the target still; the gimbal oscillates +-amp (about rate * tau) around it.
class RelayTune {
 public:
  explicit RelayTune(RelayCfg c = {}) : c_(c) {}
  void start(int64_t t_ns);
  bool active() const { return active_; }
  // Goal angle samples of this axis (STATUS, rad, +right/+up) with their time: for the lag/scale fit.
  void add_goal(int64_t t_ns, double g);
  // One camera frame. e = target angle relative to the camera axis (+right / +up), valid = measured
  // this frame, pipe_s = capture -> now. Returns the jog direction (+1 / -1), 0 when finished.
  int frame(int64_t t_cap, bool valid, double e, double pipe_s, int64_t now);
  void abort(const std::string& why);
  const RelayResult& result() const { return r_; }

 private:
  void finish();
  RelayCfg c_;
  bool active_ = false;
  int dir_ = 0;
  int64_t t0_ = 0, t_last_valid_ = 0;
  bool have_prev_ = false;
  int64_t t_prev_ = 0;
  double e_prev_ = 0;
  std::vector<int64_t> cross_;    // downward zero crossings of e (interpolated capture time)
  std::vector<std::pair<int64_t, double>> e_, g_;
  double pipe_sum_ = 0;
  int pipe_n_ = 0;
  RelayResult r_;
};

// Target rate for the feed-forward, from raw samples of the absolute bearing (camera angle of the
// target + gimbal angle at the same capture time), fitted by least squares over the last window.
// Field 2026-12-08: the rate from the gimbal-fixed estimator (rel_d) + the goal rate (g_d) did not
// cancel while the gimbal accelerated (the estimator lags, the goal rate does not), so the
// feed-forward saw the gimbal's own motion as target motion and pushed it further: large swings on
// a close phone. Both parts are now taken from the same instant, so the gimbal motion cancels.
class TargetRate {
 public:
  explicit TargetRate(double window_s = 0.2, int min_n = 5) : win_(window_s), min_n_(min_n) {}
  void add(int64_t t_ns, double abs_rad);
  void reset() { n_ = 0; }
  bool rate(double* r) const;   // rad/s; false = too few samples in the window

 private:
  static constexpr int kCap = 64;
  double win_;
  int min_n_;
  int64_t t_[kCap] = {};
  double x_[kCap] = {};
  int n_ = 0, head_ = 0;
};

// Absolute-bearing alpha-beta tracker, one axis ("Best" aim, 2026-12-08). Input: the raw measured
// bearing of the target in the base frame (camera angle + gimbal angle at the same capture time),
// so the gimbal's own motion cancels before filtering and the filter only ever sees the target.
// That keeps the estimator OUT of the feedback loop (the IMM on the camera-relative angle is inside
// it). Output: position / rate at any time, with the rate deadband and cap used for prediction and
// feed-forward. After max_age without a measurement the rate is dropped (target held, not chased).
class AbsTrack {
 public:
  void reset() { init_ = false; }
  bool ok() const { return init_; }
  int64_t t_last() const { return t_; }   // time of the last update (C1: aim at it, no prediction)
  void update(int64_t t_ns, double z, double alpha, double beta);
  // rate used for prediction / feed-forward: 0 below v_db, clamped to +-v_max, 0 when stale
  double rate(int64_t now_ns, double v_db, double v_max, double max_age_s) const;
  // position at t (prediction from the last update with the gated rate, horizon capped)
  double at(int64_t t_ns, double v_db, double v_max, double max_age_s, double max_h_s) const;

 private:
  bool init_ = false;
  int64_t t_ = 0;
  double x_ = 0, v_ = 0;
};

// Keeps K * tau constant: K_eff = K * clamp(tau_ref / tau_now, 0.5, 1). tau = vision latency (EMA)
// + the rest of the loop (UART, STM32, servo), measured by RelayTune or a default.
class LatencySched {
 public:
  void update(double pipe_s);
  void set_ref() { ref_ = have_ ? ema_ + rest_ : 0; }   // "the K set now was tuned at this delay"
  void set_rest(double rest_s) { rest_ = rest_s; }
  double factor() const;
  double pipe_s() const { return ema_; }
  double tau_s() const { return ema_ + rest_; }

 private:
  bool have_ = false;
  double ema_ = 0, ref_ = 0, rest_ = 0.03;
};

}  // namespace los
