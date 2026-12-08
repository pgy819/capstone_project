// Delay compensation and relay identification (src/control/servo_comp.*).
#include <cmath>

#include "control/servo_comp.hpp"
#include "test_util.hpp"

using namespace rcws;

namespace {
constexpr double kDeg = M_PI / 180;
}

TEST(comp_static_target) {
  // target 2 deg right of the camera at capture; the gimbal was at 10 deg and has since reached
  // 11.5 deg (goal at arrival): the STM32 must only be asked for 0.5 deg more
  CompIn c;
  c.rel = 2 * kDeg; c.rel_d = 0;
  c.g_ref = 10 * kDeg; c.g_d = 0;
  c.goal_arr = 11.5 * kDeg;
  c.horizon_s = 0.08;
  const CompOut o = compute_comp(c);
  CHECK_NEAR(o.err / kDeg, 0.5, 1e-9);
  CHECK_NEAR(o.rate, 0, 1e-12);
}

TEST(comp_moving_target_ff) {
  // target moves +20 deg/s; the camera sees it +5 deg/s because the gimbal turns +15 deg/s
  CompIn c;
  c.rel = 1 * kDeg; c.rel_d = 5 * kDeg;
  c.g_ref = 0; c.g_d = 15 * kDeg;
  c.goal_arr = 0;
  c.horizon_s = 0.1;
  c.ff = 0.5;
  const CompOut o = compute_comp(c);
  CHECK_NEAR(o.v_target / kDeg, 20, 1e-9);
  CHECK_NEAR(o.err / kDeg, 1 + 20 * 0.1, 1e-9);
  CHECK_NEAR(o.rate / kDeg, 10, 1e-9);
  c.horizon_s = 5;                       // capped at 0.25 s
  CHECK_NEAR(compute_comp(c).err / kDeg, 1 + 20 * 0.25, 1e-9);
}

TEST(goal_counts_to_angle) {
  CHECK_NEAR(goal_to_rad(2048 + 4096.0 / 360, +1) / kDeg, 1.0, 1e-9);
  CHECK_NEAR(goal_to_rad(2048 + 4096.0 / 360, -1) / kDeg, -1.0, 1e-9);
}

// Closed relay loop: 30 fps camera, vision latency 50 ms, UART 3 ms, servo lag 30 ms, still target.
static RelayResult run_relay(double scale_true, double* tau_true) {
  const double fps = 30, pipe = 0.050, uart = 0.003, lag = 0.030, r = 12 * kDeg;
  RelayCfg cfg;
  RelayTune tune(cfg);
  const int64_t ms = 1000000;
  const double dt = 0.0005;
  // goal path: piecewise constant rate, changes take effect at decision + uart
  struct Change { double t; int dir; };
  std::vector<Change> ch{{0.0, 0}};
  auto goal = [&](double t) {           // integrate the rate changes up to t
    double g = 0, tp = 0;
    int d = 0;
    for (const auto& c : ch) {
      if (c.t > t) break;
      g += d * r * (c.t - tp);
      tp = c.t;
      d = c.dir;
    }
    return g + d * r * (t - tp);
  };
  const double target = 1.0 * kDeg;
  tune.start(0);
  double next_frame = 0, next_status = 0;
  int dir_cmd = 0;
  for (double t = 0; t < 10 && (tune.active() || t == 0); t += dt) {
    if (t >= next_status) { tune.add_goal(int64_t(t * 1e9), goal(t)); next_status += 0.02; }
    if (t >= next_frame) {
      const double t_cap = next_frame;
      next_frame += 1.0 / fps;
      // processed pipe seconds later; to keep the simulation simple the decision uses the image of t_cap
      const double g_phys = goal(t_cap - lag);
      const double e = target - scale_true * g_phys;
      const double t_dec = t_cap + pipe;
      const int d = tune.frame(int64_t(t_cap * 1e9), true, e, pipe, int64_t(t_dec * 1e9));
      if (d != dir_cmd && d != 0) { ch.push_back({t_dec + uart, d}); dir_cmd = d; }
    }
  }
  *tau_true = pipe + uart + lag;
  (void)ms;
  return tune.result();
}

TEST(relay_measures_delay_lag_scale) {
  double tau = 0;
  const RelayResult r = run_relay(1.0, &tau);
  CHECK(r.ok);
  // frame quantisation adds up to one frame period (33 ms) to the switching delay
  CHECK(r.tau_s >= tau - 0.005 && r.tau_s <= tau + 0.040);
  CHECK_NEAR(r.lag_s, 0.030, 0.011);
  CHECK_NEAR(r.scale, 1.0, 0.05);
  CHECK(r.r2 > 0.95);
  CHECK(r.comp_ok());
  CHECK(r.k_off > 3 && r.k_off < 12);
  CHECK_NEAR(r.k_on, r.k_off, 1e-9);
  std::printf("    tau %.1f ms (true loop %.1f), lag %.0f ms, scale %.3f, K off %.1f on %.1f\n", r.tau_s * 1e3, tau * 1e3,
              r.lag_s * 1e3, r.scale, r.k_off, r.k_on);
}

TEST(relay_flags_wrong_sign) {
  double tau = 0;
  const RelayResult r = run_relay(-1.0, &tau);   // wrong sign: the relay runs away -> abort, never comp_ok
  CHECK(!r.comp_ok());
}

TEST(latency_sched_keeps_k_tau) {
  LatencySched s;
  s.set_rest(0.03);
  for (int i = 0; i < 200; i++) s.update(0.05);
  s.set_ref();
  CHECK_NEAR(s.factor(), 1.0, 1e-6);
  for (int i = 0; i < 400; i++) s.update(0.13);   // vision slowed down: tau 80 -> 160 ms
  CHECK_NEAR(s.factor(), 0.5, 0.02);
  for (int i = 0; i < 400; i++) s.update(0.02);   // faster than tuned: never above the set K
  CHECK_NEAR(s.factor(), 1.0, 1e-6);
}

TEST(target_rate_cancels_gimbal_motion) {
  // still target at 3 deg while the gimbal accelerates toward it: the absolute bearing stays 3 deg
  TargetRate tr;
  for (int k = 0; k < 12; ++k) {
    const double t = k / 45.0, g = 0.5 * 40 * t * t * kDeg;   // gimbal accelerating at 40 deg/s^2
    const double rel = 3 * kDeg - g;                            // what the camera sees
    tr.add(int64_t(t * 1e9), rel + g);
  }
  double r = 1;
  CHECK(tr.rate(&r));
  CHECK_NEAR(r / kDeg, 0.0, 1e-6);
  // target moving at 20 deg/s with box jitter +-0.2 deg
  TargetRate tm;
  for (int k = 0; k < 12; ++k) {
    const double t = k / 45.0;
    tm.add(int64_t(t * 1e9), (20 * t + ((k % 2) ? 0.2 : -0.2)) * kDeg);
  }
  CHECK(tm.rate(&r));
  CHECK_NEAR(r / kDeg, 20.0, 3.0);
  // a gap longer than the window starts over
  tm.add(int64_t(2e9), 0);
  CHECK(!tm.rate(&r));
}

TEST(abs_track_follows_ramp_and_stops) {
  AbsTrack a;
  const double dt = 1 / 60.0;
  int k = 0;
  double t = 0;
  auto meas = [&](double truth) { const double n = ((k++ % 3) - 1) * 0.15 * kDeg; return truth + n; };
  for (; t < 1.0; t += dt) a.update(int64_t(t * 1e9), meas(20 * kDeg * t), 0.5, 0.1);   // 20 deg/s ramp
  double v = a.rate(int64_t(t * 1e9), 2 * kDeg, 60 * kDeg, 0.25);
  CHECK_NEAR(v / kDeg, 20.0, 2.0);
  CHECK_NEAR(a.at(int64_t((t + 0.1) * 1e9), 2 * kDeg, 60 * kDeg, 0.25, 0.15) / kDeg, 20 * (t + 0.1) - 20 * dt, 0.6);
  const double stop = 20 * t;
  for (double t2 = t; t2 < t + 0.6; t2 += dt) a.update(int64_t(t2 * 1e9), meas(stop * kDeg), 0.5, 0.1);   // target stops
  v = a.rate(int64_t((t + 0.6) * 1e9), 2 * kDeg, 60 * kDeg, 0.25);
  CHECK(std::abs(v) < 2 * kDeg + 1e-9);               // rate decayed under the deadband
  // stale: no measurement for 0.3 s -> no rate, position held
  CHECK(a.rate(int64_t((t + 0.95) * 1e9), 2 * kDeg, 60 * kDeg, 0.25) == 0.0);
}
