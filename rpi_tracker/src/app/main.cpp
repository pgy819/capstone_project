// los_vision - Stage 1 (Step 1) runtime: object recognition + tracking + logging on Pi 5.
// The gimbal is fixed in Step 1; estimates are absolute LOS angles in the camera mount frame.
//
//   los_vision --config config/los.ini --source camera --detector hailo --log run.rlog
//   los_vision --source synthetic --detector oracle --frames 1200          (PC, no hardware)
//   los_vision --source replay:run.rclip --detector replay:run.rlog --log replay.rlog
#include <atomic>
#include <unistd.h>
#include <csignal>
#include <cstdlib>
#include <cstdio>
#include <cstring>
#include <iostream>
#include <memory>
#include <string>

#include "camera/frame_source.hpp"
#include "common/clock.hpp"
#include "common/config.hpp"
#include "common/rt.hpp"
#include "detect/detector.hpp"
#include "estimation/camera_model.hpp"
#include "perception/perception.hpp"
#include "record/binlog.hpp"
#include "record/clip.hpp"
#include "sim/synthetic.hpp"
#include "app/preview_server.hpp"
#include "app/operator.hpp"
#include "app/web_util.hpp"
#include "control/servo_comp.hpp"
#include "link/uart_link.hpp"
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>
#ifdef LOS_HAVE_HAILO
#include "detect/hailo_detector.hpp"
#endif

using namespace los;

namespace {
std::atomic<bool> g_stop{false};
void on_signal(int) {
  if (g_stop.exchange(true)) _exit(130);  // second Ctrl-C: leave immediately
}

struct Args {
  std::string config, source = "camera", detector = "hailo", log;
  int frames = 0;          // 0 = until Ctrl-C / end of stream
  int print_every = 120;
  double clip_seconds = -1;
  int preview_port = 0;    // 0 = off
  bool window = false;     // on-screen popup on the Pi desktop
  int preview_fps = 10;
  std::string preview_view = "plain";  // plain | stack
  std::string scenario = "sine";       // synthetic source only (v4 scenario set)
  std::string record;                  // directory: annotated frames at 30 fps of scene time (demo video)
  std::string uart;                    // STM32 link device (packet v2), empty = off
  int uart_baud = LINK_BAUD_DEFAULT;
  double link_lead_ms = 0;             // extra prediction of the sent aim beyond the processing time (web: live)
  // STM32 loop gains (web: live). K = loop speed [1/s] (63 % of a step in 1/K s); d = KD / KP.
  // First field gains were K 2.35 /s (0.43 s) - too slow (2026-12-03).
  // field tuning 2026-12-07 (monitor target, 20 deg/s stop-go): K 6 keeps overshoot <= 0.3 deg with
  // settling <= 0.2 s on both axes; K 8 doubles the overshoot. Lag while moving ~ 1/K (175-185 ms).
  double k_pan = 6.0, k_tilt = 6.0, d_ratio = 3.0;   // D 6 amplified box jitter on close objects
  // deadband per axis [deg]: no correction inside (stops hunting at rest). 1 v1 px = 0.0467 deg.
  double db_pan_deg = 0.3, db_tilt_deg = 0.3;
  // hold zone that grows with the target: no correction while the target centre is within this
  // fraction of its own box size from the aim point. A close (big) object's box centre jitters by a
  // few % of the box every frame; without this the gimbal chases that jitter (field 2026-12-03).
  double hold_frac = 0.0;   // off by default since 12-08 (the old hard zone made close targets swing); web: live
  // delay compensation (control/servo_comp.hpp), web: live. comp = Smith-type self-motion
  // compensation (Pi + STM32 LINK_F_SELF_COMP), ff = share of the target rate sent as feed-forward,
  // sched = keep K x tau constant when the vision latency changes. Off until checked on the gimbal.
  bool comp = false;
  bool best_pred = true;   // 12-16 C0~C3 study: Best predicts the bearing to (arrival + servo lag); off = use the
                           // latest measured bearing (step C1: time-synced absolute bearing, no prediction)
  bool posfb = true;       // 12-09: measured servo position (POS frames) for the absolute bearing
  // field 2026-12-08 (K 6, 17 deg/s stop-go): FF 50 % cuts the lag 169 -> 92 ms (pan) / 171 -> 102 ms
  // (tilt) for 0.1 / 0.4 deg overshoot; 70 % and up overshoots 0.7-2.4 deg (rate x delay).
  double ff = 0.3;   // Best default (12-08)
  bool sched = true;
  // aim source (web: live). "filter": the estimator's prediction of the relative angle (IMM, as
  // tuned 12-07). "raw": the measured box centre of this frame, lightly smoothed (EMA, like the team
  // code's alpha filter), no prediction. The IMM was chosen on open-loop logs (camera fixed); in the
  // closed loop it also sees the gimbal's own motion. Raw is the A/B check for that (12-08).
  bool aim_raw = false;
  bool aim_best = true;    // default since 12-08 (field comparison); // "Best": absolute alpha-beta + Smith + feed-forward (see below)
  double raw_alpha = 0.5;
  std::string web_root = "web";        // operator web page (index.html) served with --preview
  double jog_dps = 20;                 // web jog rate at full deflection
};

void usage() {
  std::cerr << "usage: los_vision [--config f.ini] [--source camera|synthetic|replay:CLIP]\n"
               "                   [--detector hailo|oracle|none|replay:RLOG] [--log out.rlog]\n"
               "                   [--frames N] [--clip-seconds S] [--print-every N]\n"
               "                   [--preview PORT] [--preview-fps N]   (live view: http://<pi>:PORT/)\n"
               "                   [--window]                           (popup window on the Pi desktop)\n"
               "                   [--preview-view plain|stack]         (stack: + detector input + NCC map)\n"
               "                   [--scenario NAME]                    (synthetic: " << scenario_names() << ")\n"
               "                   [--record DIR]                       (annotated frames, 30 fps of scene time:\n"
               "                                                         ffmpeg -framerate 30 -i DIR/f_%05d.jpg demo.mp4)\n"
               "                   [--uart /dev/serial0] [--uart-baud 115200] [--link-lead-ms 0]\n"
               "                                                        (drive the STM32: packet v2 AIM frames)\n"
               "                   [--web-root DIR] [--jog-dps 20]      (operator page at http://<pi>:PORT/)\n";
}

bool parse(int argc, char** argv, Args* a) {
  for (int i = 1; i < argc; ++i) {
    std::string k = argv[i];
    auto val = [&](std::string* out) { if (i + 1 >= argc) return false; *out = argv[++i]; return true; };
    std::string v;
    if (k == "--config" && val(&a->config)) continue;
    if (k == "--source" && val(&a->source)) continue;
    if (k == "--detector" && val(&a->detector)) continue;
    if (k == "--log" && val(&a->log)) continue;
    if (k == "--frames" && val(&v)) { a->frames = std::stoi(v); continue; }
    if (k == "--print-every" && val(&v)) { a->print_every = std::stoi(v); continue; }
    if (k == "--clip-seconds" && val(&v)) { a->clip_seconds = std::stod(v); continue; }
    if (k == "--preview" && val(&v)) { a->preview_port = std::stoi(v); continue; }
    if (k == "--preview-fps" && val(&v)) { a->preview_fps = std::stoi(v); continue; }
    if (k == "--window") { a->window = true; continue; }
    if (k == "--scenario" && val(&a->scenario)) continue;
    if (k == "--record" && val(&a->record)) continue;
    if (k == "--uart" && val(&a->uart)) continue;
    if (k == "--uart-baud" && val(&v)) { a->uart_baud = std::stoi(v); continue; }
    if (k == "--link-lead-ms" && val(&v)) { a->link_lead_ms = std::stod(v); continue; }
    if (k == "--k-pan" && val(&v)) { a->k_pan = std::stod(v); continue; }
    if (k == "--k-tilt" && val(&v)) { a->k_tilt = std::stod(v); continue; }
    if (k == "--d-ratio" && val(&v)) { a->d_ratio = std::stod(v); continue; }
    if (k == "--web-root" && val(&a->web_root)) continue;
    if (k == "--jog-dps" && val(&v)) { a->jog_dps = std::stod(v); continue; }
    if (k == "--preview-view" && val(&a->preview_view)) {
      if (a->preview_view != "plain" && a->preview_view != "stack") return false;
      continue;
    }
    return false;
  }
  return true;
}

double deg(double r) { return r * 180.0 / M_PI; }

// web page target classes (COCO ids of the fixed YOLOv8s HEF)
struct WebClass {
  const char* name;
  int coco;
};
constexpr WebClass kClasses[] = {{"phone", 67}, {"ball", 32}, {"person", 0}};
const char* class_name(int coco) {
  for (const auto& c : kClasses) if (c.coco == coco) return c.name;
  return "other";
}
const char* guard_name(uint8_t g) {
  static const char* k[] = {"RUN", "HOLD", "TORQUE_OFF", "RAMP", "ESTOP"};
  return g < 5 ? k[g] : "?";
}
double goal_deg(uint16_t g, uint16_t home) { return (int(g) - int(home)) * 360.0 / 4096.0; }

// rid >= 0: reply to the web command that carried this request id (command feedback on the page)
std::string event_json(const char* level, const std::string& text, long rid = -1) {
  char t[32];
  std::snprintf(t, sizeof t, "%.3f", now_ns() * 1e-9);
  std::string j = std::string("{\"type\":\"event\",\"t\":") + t + ",\"level\":\"" + level + "\",\"text\":\"" +
                  web::json_escape(text) + "\"";
  if (rid >= 0) j += ",\"rid\":" + std::to_string(rid);
  return j + "}";
}

// Self-check for the web page (connection check): camera, detector, STM32 link, servo answers.
struct SelfCheck {
  int64_t t_start = 0;     // 0 = idle
  uint64_t frames0 = 0, batches0 = 0;
};

}  // namespace

int main(int argc, char** argv) {
  Args args;
  if (!parse(argc, argv, &args)) { usage(); return 2; }
  Config cfg;
  if (!args.config.empty()) {
    std::string err;
    if (!cfg.load_ini(args.config, &err)) { std::cerr << err; if (err.find("cannot open") != std::string::npos) return 2; }
  }
  if (!args.log.empty()) cfg.rt.log_path = args.log;
  if (args.clip_seconds >= 0) cfg.rt.clip_seconds = args.clip_seconds;
  std::signal(SIGINT, on_signal);
  std::signal(SIGTERM, on_signal);

  // ---- source
  std::unique_ptr<IFrameSource> src;
  SyntheticSource* synth = nullptr;
  ReplaySource* replay = nullptr;
  if (args.source == "camera") {
    src = make_libcamera_source(cfg.cam);
    if (!src) { std::cerr << "built without libcamera\n"; return 1; }
  } else if (args.source == "synthetic") {
    bool ok = false;
    int nf = args.frames;
    SynthTraj tr = make_scenario(args.scenario, cfg.cam, &nf, &ok);
    if (!ok) { std::cerr << "unknown scenario " << args.scenario << " (" << scenario_names() << ")\n"; return 2; }
    if (args.scenario == "sine" && args.frames <= 0) nf = 1200;
    auto s = std::make_unique<SyntheticSource>(cfg.cam, tr, nf);
    synth = s.get();
    src = std::move(s);
  } else if (args.source.rfind("replay:", 0) == 0) {
    auto s = std::make_unique<ReplaySource>(args.source.substr(7));
    replay = s.get();
    src = std::move(s);
  } else { usage(); return 2; }

  std::string err;
  if (!src->start(&err)) { std::cerr << "source: " << err << "\n"; return 1; }

  // ---- detector
  std::unique_ptr<IDetector> det;
  const cv::Size default_in(640, 640);
  if (args.detector == "hailo") {
#ifdef LOS_HAVE_HAILO
    det = make_hailo_detector(cfg.det, &err);
    if (!det) { std::cerr << "hailo: " << err << "\n"; return 1; }
#else
    std::cerr << "built without HailoRT\n";
    return 1;
#endif
  } else if (args.detector == "oracle") {
    if (!synth) { std::cerr << "oracle detector needs --source synthetic\n"; return 2; }
    auto o = std::make_unique<OracleDetector>(*synth, default_in, OracleCfg{});
    o->max_in_flight = cfg.det.max_in_flight;
    det = std::move(o);
  } else if (args.detector.rfind("replay:", 0) == 0) {
    if (!replay) { std::cerr << "replay detector needs --source replay:CLIP\n"; return 2; }
    auto r = std::make_unique<ReplayDetector>(args.detector.substr(7), default_in, [replay] { return replay->current_seq(); });
    if (!r->ok()) { std::cerr << "cannot read detections from log\n"; return 1; }
    det = std::move(r);
  } else if (args.detector == "none") {
    det = make_null_detector(default_in);
  } else { usage(); return 2; }

  // ---- pipeline
  CameraModel cam(cfg.intr);
  BinLog log;
  if (!cfg.rt.log_path.empty() && !log.open(cfg.rt.log_path, cfg.dump(), cfg.rt.logger_cpu))
    std::cerr << "warning: cannot open log " << cfg.rt.log_path << "\n";
  Perception per(cfg, cam, det.get(), log.is_open() ? &log : nullptr,
                 [](int64_t) { return GimbalPose{0, 0}; });  // Step 1: gimbal fixed
  ClipRecorder clip;
  UartLink link;
  if (!args.uart.empty()) {
    if (!link.open(args.uart, args.uart_baud, &err)) { std::cerr << "uart: " << err << "\n"; return 1; }
    std::cerr << "uart: STM32 link on " << args.uart << " @ " << args.uart_baud << " (packet v2)\n";
  }
  uint8_t link_seq = 0;
  // hold-zone hysteresis state per axis (see the hold zone after op.frame)
  struct HoldHyst { bool moving = false; int below = 0; };
  constexpr double kHoldStopRatio = 0.5;
  constexpr int kHoldStopDwell = 2;
  constexpr double kHoldCapDeg = 0.6;   // hold zone never larger than this, however close the target
  HoldHyst hold_pan, hold_tilt;
  // delay compensation / identification state
  const GimbalSigns gsign;
  double comp_lag[2] = {0.045, 0.050};  // goal -> image lag per axis [s] (RelayTune; 12-07 measured 45 / 50 ms)
  constexpr double kUartS = 0.003;      // Pi write -> STM32 frame (16-32 B at 115200 + DMA poll)
  RelayCfg relay_cfg;
  RelayTune tune(relay_cfg);
  int tune_axis = -1;                   // -1 idle, 0 pan, 1 tilt
  RelayResult tune_res[2];
  int64_t tune_goal_t = 0;
  LatencySched sched;
  TargetRate trate[2];                   // absolute target rate per axis (feed-forward)
  // Near / far handling (field 2026-12-08: a phone at 15-20 cm made the gimbal oscillate hard while
  // locking on, 60 cm and more was fine). The closer the target, the more of the loop gets worse at
  // once: the camera sits off the rotation axes so the image moves more than the gimbal turned
  // (parallax raises the loop gain), the box centre jitters by several degrees, frames take longer to
  // process, and the box gets cut by the image edge. One continuous schedule on the angular box size:
  //   far  (box <= kNearFromDeg): gains as tuned
  //   near (box >= kNearFullDeg): K x kNearK, D x kNearD, no feed-forward
  // linear in between (no switching point to chatter on), box size smoothed over ~0.3 s.
  // kNearK 0.5 -> 0.62 (field 12-08, live_1208_210805: too slow up close; the phone sat at box
  // 40-47 deg where K was ~2.1, gimbal p-p = target p-p, no self-oscillation, error SD 10-15 deg):
  // +0.5 K there (2.1 -> 2.6), 35 deg 3.0 -> 3.7, 60 deg ~0.9 -> 1.1.
  constexpr double kNearFromDeg = 15.0, kNearFullDeg = 35.0, kNearK = 0.62, kNearD = 0.3;
  double box_deg = 0.0, near = 0.0;
  bool posfb_used = false;   // last frame used the measured servo position
  // Release slowly (field 2026-12-08): a target pulled away fast made the box shrink in ~0.3 s and
  // the gains jump back to full at once, and the gimbal rang. Near/close may rise at once (gains
  // drop at once, the safe side) but fall at most 1/kNearRelaxS per second (full -> far in 1.5 s).
  constexpr double kNearRelaxS = 1.5;
  int64_t t_near_ns = 0;
  double raw_f[2] = {0, 0};             // smoothed raw aim (aim_raw)
  AbsTrack abs_trk[2];                  // "Best" aim: absolute alpha-beta per axis
  int abs_id = -1;
  int raw_id = -1;
  // Very close (field 2026-12-08: "a very small K rather than holding still"): past kNearFullDeg the
  // gain keeps falling, to kCloseK of the near value at kCloseFullDeg (phone ~10 cm from the lens):
  // K 6 -> 3 at 35 deg -> about 0.9 at 60 deg and beyond. Still follows, never fast.
  // kCloseK 0.3 -> 0.43 -> 0.56 (field 12-08, servo P 64: no self-oscillation up close, still slow):
  // K at 60 deg and beyond 1.1 -> 1.6 -> 2.1.
  constexpr double kCloseFullDeg = 60.0, kCloseK = 0.56;
  double close_ = 0.0;
  // Demo safety: with no target for kIdleHomeS the gimbal returns slowly to the front instead of
  // resting at an extreme angle for hours.
  constexpr double kIdleHomeS = 10.0;
  int64_t t_last_follow = 0;
  constexpr double kFfDeadband = 2.0 * M_PI / 180;   // still target: no drift from box jitter
  constexpr double kFfMax = 60.0 * M_PI / 180;       // never feed more than 60 deg/s
  double k_sent[2] = {0, 0}, d_sent = 0;
  double ms_err[2] = {0, 0};            // mean-square tracking error (raw camera angle, ~3 s window)
  int64_t t_err_prev = 0;
  uint8_t gain_seq = 0;
  bool gain_dirty = true;     // first frame carries the gains
  int64_t t_gain_sent = 0;
  uint32_t link_rx_logged = 0, link_pos_logged = 0;
  OperatorCfg ocfg;
  ocfg.jog_dps = args.jog_dps;
  Operator op(ocfg);
  int target_coco = det ? det->target_class() : 67;
  int last_capture_lock = -1;
  TrackState prev_state = TrackState::SEARCH;
  int prev_guard = -1;
  bool prev_link_fresh = false;
  SelfCheck check;
  check.t_start = now_ns();
  double det_ms = 0;
  uint32_t last_det_seq = 0;
  PreviewServer preview;
  const bool want_view = args.preview_port > 0 || args.window;
  if (want_view) {
    if (args.window && !std::getenv("DISPLAY") && !std::getenv("WAYLAND_DISPLAY")) {
      std::cerr << "--window: no desktop session (DISPLAY unset). Over SSH run with: DISPLAY=:0 ./build/los_vision ...\n";
      args.window = false;
    }
    const bool stack = args.preview_view == "stack";
    preview.set_stack(stack);
    preview.set_web_root(args.web_root);
    per.set_preview_capture(stack);
    if (preview.start(args.preview_port, args.window, cfg.rt.logger_cpu, &err)) {
      if (args.preview_port > 0) std::cerr << "web page: open http://<pi-address>:" << args.preview_port << "/ in a browser\n";
      if (args.window) std::cerr << "preview: popup window 'LOS Stage 1' on the Pi desktop\n";
    } else {
      std::cerr << "preview disabled: " << err << "\n";
    }
  }
  double last_fps = 0, last_proc = 0;
  int64_t t_prev_frame = 0;
  int64_t t_preview = 0;
  int n_rec = 0;
  if (!args.record.empty() && args.source == "camera")
    std::cerr << "--record renders on the vision thread: use it with synthetic or replay sources\n";

  if (args.source == "camera") set_thread_rt(cfg.rt.vision_cpu, cfg.rt.vision_prio, "vision");

  uint64_t n = 0, dropped = 0;
  int64_t t_print = now_ns();
  double proc_max_ms = 0, proc_sum_ms = 0;
  while (!g_stop) {
    Frame fr;
    if (!src->grab(&fr, 200)) {
      if (src->eos()) break;
      continue;
    }
    if (n == 0 && cfg.rt.clip_seconds > 0) {
      if (!clip.init(fr.view, cfg.rt.clip_seconds, cfg.cam.fps)) std::cerr << "clip init failed\n";
    }
    dropped += fr.dropped;
    const int64_t t0 = now_ns();
    // ---- operator commands from the web page (applied between frames)
    for (const std::string& cmd : preview.take_commands()) {
      const int64_t tc = now_ns();
      const std::string k = web::json_str(cmd, "cmd").value_or("");
      const int id = int(web::json_num(cmd, "id").value_or(-1));
      std::string say;
      if (k == "stop_track" || k == "keep") preview.mark_answered(id);
      if (k == "stop_track") { per.op_stop_target(id); say = "Stopped tracking #" + std::to_string(id) + " (excluded)"; }
      else if (k == "keep") { op.set_mode(OpMode::AUTO, tc); say = "Keep tracking #" + std::to_string(id); }
      else if (k == "select") { per.op_select(id); op.set_mode(OpMode::AUTO, tc); say = "Switched to target #" + std::to_string(id); }
      else if (k == "clear_stops") { per.op_clear_exclusions(); say = "Cleared excluded targets"; }
      else if (k == "mode") {
        const bool aut = web::json_str(cmd, "value").value_or("") == "auto";
        say = op.set_mode(aut ? OpMode::AUTO : OpMode::MANUAL, tc) ? (aut ? "Mode: AUTO" : "Mode: MANUAL (hold)")
                                                                   : "Mode change rejected: clear E-STOP first";
      } else if (k == "jog") {
        op.jog(web::json_num(cmd, "pan").value_or(0), web::json_num(cmd, "tilt").value_or(0), tc);
      } else if (k == "home") { op.home(tc); say = "Returning to home position"; }
      else if (k == "set_home") {
        say = op.set_home(tc) ? "Set home: current pose stored as front (servo centre 2048)"
                              : "Set home rejected: press E-STOP first and place the gimbal at the front by hand";
      }
      else if (k == "tune") {
        if (web::json_str(cmd, "preset").value_or("") == "team") {
          // team ball5_2_best.ino (wheel mode, verified on this gimbal): Kp 5.5 / 6 steps/s per px,
          // Kd/Kp ~2 per frame, deadzone 22 / 16 px, converted at ~0.105-0.16 deg per team px (mid)
          args.k_pan = 3.8; args.k_tilt = 4.1; args.d_ratio = 2.0;
          args.db_pan_deg = 2.9; args.db_tilt_deg = 2.1;
        }
        args.hold_frac = std::clamp(web::json_num(cmd, "hold") .value_or(args.hold_frac * 100.0) / 100.0, 0.0, 0.5);
        args.db_pan_deg = std::clamp(web::json_num(cmd, "db_pan").value_or(args.db_pan_deg), 0.0, 10.0);
        args.db_tilt_deg = std::clamp(web::json_num(cmd, "db_tilt").value_or(args.db_tilt_deg), 0.0, 10.0);
        args.k_pan = std::clamp(web::json_num(cmd, "k_pan").value_or(args.k_pan), 0.5, 25.0);
        args.k_tilt = std::clamp(web::json_num(cmd, "k_tilt").value_or(args.k_tilt), 0.5, 25.0);
        args.d_ratio = std::clamp(web::json_num(cmd, "d").value_or(args.d_ratio), 0.0, 20.0);
        args.link_lead_ms = std::clamp(web::json_num(cmd, "lead_ms").value_or(args.link_lead_ms), 0.0, 100.0);
        gain_dirty = true;
        sched.set_ref();   // the K set now is right for the delay seen now
        char t[128];
        std::snprintf(t, sizeof t, "Tuning: K %.1f / %.1f /s, D %.1f, lead %.0f ms, deadband %.2f / %.2f deg",
                      args.k_pan, args.k_tilt, args.d_ratio, args.link_lead_ms, args.db_pan_deg, args.db_tilt_deg);
        say = t;
      }
      else if (k == "autotune") {
        if (web::json_str(cmd, "action").value_or("start") == "stop") {
          if (tune_axis >= 0) { tune.abort("stopped from the web page"); tune_axis = -1; }
          say = "Auto-tune stopped";
        } else if (op.estopped() || op.mode() != OpMode::AUTO) {
          say = "Auto-tune needs Auto mode without E-STOP";
        } else if (per.state() != TrackState::TRACK || !link.is_open()) {
          say = "Auto-tune: lock a target first (and connect the STM32)";
        } else {
          tune_axis = 0;
          tune.start(tc);
          tune_goal_t = tc;
          say = "Auto-tune: hold the phone STILL. Pan, then tilt oscillate about 1-2 deg for a few seconds";
        }
      }
      else if (k == "ctl") {
        bool refused = false;
        if (const auto v = web::json_str(cmd, "posfb")) { args.posfb = *v == "on"; gain_dirty = true; }
        if (const auto v = web::json_str(cmd, "pred")) { args.best_pred = *v == "on"; gain_dirty = true; }
        if (const auto v = web::json_str(cmd, "comp")) {
          const bool on = *v == "on";
          // a wrong sign would double the gimbal motion instead of removing it: only after Auto-tune
          // has checked sign, scale and lag on this gimbal
          if (on && !(tune_res[0].comp_ok() && tune_res[1].comp_ok())) refused = true;
          else if (on != args.comp) {
            args.comp = on;   // K stays as set: on/off must be compared at the same K (field 2026-12-07)
            gain_dirty = true;
            sched.set_ref();
          }
        }
        const double ff0 = args.ff;
        args.ff = std::clamp(web::json_num(cmd, "ff").value_or(args.ff * 100.0) / 100.0, 0.0, 1.0);
        if (args.ff != ff0) gain_dirty = true;   // logs a gains note with the new ff
        if (const auto v = web::json_str(cmd, "sched")) { args.sched = *v == "on"; sched.set_ref(); gain_dirty = true; }
        if (const auto v = web::json_str(cmd, "aim")) {
          args.aim_raw = *v == "raw";
          args.aim_best = *v == "best";
          if (args.aim_best && web::json_str(cmd, "preset").value_or("") == "best") {
            // Field 12-08 (live_1208_204225): K 8 / D 1 from the simulation rang at ~1 Hz on a far
            // target (gimbal 16 deg p-p, target 6 deg) — the real servo lag is not the model's.
            // Back to the measured, stable tuning K 6 / D 3; FF 30 % kept.
            args.k_pan = args.k_tilt = 6.0;
            args.ff = 0.3;
            args.d_ratio = 3.0;
            args.hold_frac = 0.0;
            args.comp = false;
          }
          for (auto& t : abs_trk) t.reset();
          gain_dirty = true;
        }
        args.raw_alpha = std::clamp(web::json_num(cmd, "raw_alpha").value_or(args.raw_alpha), 0.1, 1.0);
        char t[160];
        std::snprintf(t, sizeof t, "Aim %s, compensation %s%s, feed-forward %.0f %%, latency schedule %s (K %.1f / %.1f)", args.aim_best ? "BEST" : args.aim_raw ? "RAW" : "filter",
                      args.comp ? "ON" : "OFF",
                      args.comp && !(tune_res[0].comp_ok() && tune_res[1].comp_ok()) ? " (not calibrated: run Auto-tune)" : "",
                      args.ff * 100.0, args.sched ? "on" : "off", args.k_pan, args.k_tilt);
        say = refused ? std::string("Compensation needs a passed Auto-tune first (sign / scale / lag check)") : std::string(t);
      }
      else if (k == "cam") {
        const bool man = web::json_str(cmd, "mode").value_or(per.camera_manual() ? "manual" : "auto") == "manual";
        per.set_camera_manual(man, int(web::json_num(cmd, "exp_us").value_or(per.camera_exposure_us())),
                              float(web::json_num(cmd, "gain").value_or(per.camera_gain())));
        char t[96];
        if (man) std::snprintf(t, sizeof t, "Camera manual: exposure %d us, gain %.1f", per.camera_exposure_us(), per.camera_gain());
        else std::snprintf(t, sizeof t, "Camera auto exposure / gain");
        say = t;
      }
      else if (k == "thr") {
        per.set_thresholds(float(web::json_num(cmd, "acquire").value_or(per.thr_acquire())),
                           float(web::json_num(cmd, "track").value_or(per.thr_track())));
        char t[96];
        std::snprintf(t, sizeof t, "Confidence: acquire %.2f, track %.2f", per.thr_acquire(), per.thr_track());
        say = t;
      }
      else if (k == "lockon") {
        const bool on = web::json_str(cmd, "value").value_or("") == "on";
        per.set_lock_on(on);
        say = on ? "Lock-On ON: keep the locked target; when it is lost or stopped, take the one nearest the image centre"
                 : "Lock-On OFF: board priority (centre, size, approach)";
      }
      else if (k == "laser") {
        const bool on = web::json_str(cmd, "value").value_or("") == "on";
        say = op.set_laser(on, tc) ? (on ? "Laser: ON" : "Laser: OFF") : "Laser rejected: clear E-STOP first";
      }
      else if (k == "s2") {   // Stage 2 levelling (los5 firmware)
        const std::string a = web::json_str(cmd, "action").value_or("");
        const uint8_t c = a == "on" ? LINK_S2CMD_LEVEL_ON : a == "off" ? LINK_S2CMD_LEVEL_OFF : a == "restart" ? LINK_S2CMD_RESTART
                        : a == "imu_init" ? LINK_S2CMD_IMU_INIT : a == "auto_on" ? LINK_S2CMD_AUTO_ON : a == "auto_off" ? LINK_S2CMD_AUTO_OFF : 0;
        if (c && link.is_open()) {
          link.send_s2cmd(c);
          say = a == "on" ? "Levelling on" : a == "off" ? "Levelling off (neutral)" : a == "restart" ? "Levelling restart"
              : a == "imu_init" ? "IMU re-init (levelling pauses ~3 s, then resumes)"
              : a == "auto_on" ? "Stage 2 auto-recovery on" : "Stage 2 auto-recovery off";
        } else {
          say = "Levelling command not sent (no STM32 link)";
        }
      }
      else if (k == "estop") { op.estop(tc); say = "E-STOP (software): servo torque off, laser off"; }
      else if (k == "estop_clear") { op.estop_clear(tc); say = "E-STOP cleared: Manual mode, servos ramping back"; }
      else if (k == "class") {
        const std::string nm = web::json_str(cmd, "name").value_or("");
        int coco = -1;
        for (const auto& wc : kClasses) if (nm == wc.name) coco = wc.coco;
        if (coco >= 0 && det && det->set_target_class(coco)) {
          target_coco = coco;
          per.op_retarget();
          last_capture_lock = -1;
          say = std::string("Detect class: ") + nm + (coco == 67 ? "" : " (tracker is tuned for phone)");
        } else {
          say = "This detector does not support changing class";
        }
      } else if (k == "selftest") { check.t_start = tc; say = "Connection check started (3 s)"; }
      else if (k == "quit") { say = "Stop requested from web UI"; g_stop = true; }
      const long rid = long(web::json_num(cmd, "rid").value_or(-1));
      if (!say.empty() && log.is_open()) {   // experiment record: what the operator changed and when
        char t[32];
        std::snprintf(t, sizeof t, "t=%.3f ", tc * 1e-9);
        log.note(std::string(t) + "cmd " + k + ": " + say);
      }
      if (!say.empty()) preview.push_event(event_json("info", say, rid));
      else if (rid >= 0) preview.push_event(event_json("ack", k, rid));   // silent commands (jog) still answer
    }
    if (check.t_start && check.frames0 == 0) { check.frames0 = n + 1; check.batches0 = per.stats().det_batches; }

    const FrameControls c = per.on_frame(fr.view);
    if (link.is_open()) {   // U1: aim to the STM32 right after the frame is processed
      const int64_t t_now = now_ns();
      const double pipe_s = (t_now - fr.view.t_sof_ns) * 1e-9;   // capture -> send
      sched.update(pipe_s);
      const LinkStatusView ls0 = link.status();
      const LinkAim_t la = op.frame(per.aim(), link_seq++, args.link_lead_ms * 1e-3, t_now, &ls0);
      LinkAim_t la_tx = la;
      // raw camera angle of the locked target in this frame (relay identification, RMS readout)
      bool raw_ok = false;
      double raw_e[2] = {0, 0};
      if (per.state() == TrackState::TRACK) {
        if (const auto bx = per.target_box()) {
          const Los l = cam.pixel_to_los(bx->cx(), bx->cy(), 0, 0, 2.0);
          raw_e[0] = l.psi;
          raw_e[1] = l.theta;
          raw_ok = true;
        }
      }
      // near / far schedule from the angular size of the locked target's box
      bool edge_x = false, edge_y = false;
      if (raw_ok) {
        if (const auto bx = per.target_box()) {
          const double sz = std::max(bx->w, bx->h) / std::max(1.0, cam.fx()) * 180 / M_PI;
          box_deg = box_deg > 0 ? box_deg + 0.15 * (sz - box_deg) : sz;
          const float m = 4.f;   // box touching the image edge: its centre is not the target centre
          edge_x = bx->x <= m || bx->x + bx->w >= fr.view.main_w - m;
          edge_y = bx->y <= m || bx->y + bx->h >= fr.view.main_h - m;
        }
      }
      {
        const double near_now = std::clamp((box_deg - kNearFromDeg) / (kNearFullDeg - kNearFromDeg), 0.0, 1.0);
        const double close_now = std::clamp((box_deg - kNearFullDeg) / (kCloseFullDeg - kNearFullDeg), 0.0, 1.0);
        const double dt = t_near_ns ? std::clamp((fr.view.t_sof_ns - t_near_ns) * 1e-9, 0.0, 0.1) : 1.0;
        t_near_ns = fr.view.t_sof_ns;
        const double fall = dt / kNearRelaxS;
        near = near_now >= near ? near_now : std::max(near_now, near - fall);
        close_ = close_now >= close_ ? close_now : std::max(close_now, close_ - fall);
      }
      const double ff_eff = args.ff * (1.0 - near);
      // Gimbal angle when the frame was captured [servo count]. 12-09: the MEASURED position (POS
      // frames) when the firmware sends it; else "goal servo-lag earlier" (a model: a wrong lag
      // leaks the gimbal's own motion into the target bearing).
      auto gimbal_at = [&](int64_t t_cap, double* g0, double* g1) -> bool {
        if (args.posfb && link.pos_at(t_cap, 0, g0) && link.pos_at(t_cap, 1, g1)) { posfb_used = true; return true; }
        posfb_used = false;
        double d;
        return link.goal_at(t_cap - int64_t(comp_lag[0] * 1e9), g0, &d) && link.goal_at(t_cap - int64_t(comp_lag[1] * 1e9), &d, g1);
      };
      // absolute target bearing per axis at the capture time (feed-forward rate, TargetRate)
      if (raw_ok) {
        double gp0, gp1;
        if (gimbal_at(fr.view.t_sof_ns, &gp0, &gp1)) {
          trate[0].add(fr.view.t_sof_ns, raw_e[0] + goal_to_rad(gp0, gsign.pan));
          trate[1].add(fr.view.t_sof_ns, raw_e[1] + goal_to_rad(gp1, gsign.tilt));
        }
      }
      if (raw_ok && la.mode == LINK_MODE_FOLLOW && t_err_prev) {
        const double a = std::min(1.0, (t_now - t_err_prev) * 1e-9 / 3.0);
        for (int i = 0; i < 2; ++i) ms_err[i] += a * (raw_e[i] * raw_e[i] - ms_err[i]);
      }
      t_err_prev = t_now;
      // aim from the raw measurement (A/B against the estimator)
      if (args.aim_raw && !args.aim_best && tune_axis < 0 && (la.mode == LINK_MODE_FOLLOW || la.mode == LINK_MODE_PREDICT)) {
        if (raw_ok && per.lock_id() == raw_id) {
          for (int i = 0; i < 2; ++i) raw_f[i] += args.raw_alpha * (raw_e[i] - raw_f[i]);
        } else if (raw_ok) {
          raw_id = per.lock_id();
          raw_f[0] = raw_e[0];
          raw_f[1] = raw_e[1];
        }
        if (raw_ok) {
          la_tx.err_pan = int16_t(std::clamp(std::lround(raw_f[0] * kCountsPerRad * LINK_ERR_SCALE), -16L * 700, 16L * 700));
          la_tx.err_tilt = int16_t(std::clamp(std::lround(raw_f[1] * kCountsPerRad * LINK_ERR_SCALE), -16L * 700, 16L * 700));
        } else {
          la_tx.err_pan = la_tx.err_tilt = 0;   // no measurement this frame: do not move on a guess
        }
        la_tx.rate_pan = la_tx.rate_tilt = 0;
      } else {
        raw_id = -1;
      }

      if (tune_axis >= 0) {   // ---- relay identification (JOG at +-rate on one axis)
        if (op.estopped() || op.mode() != OpMode::AUTO) tune.abort("stopped (E-STOP or manual mode)");
        for (const auto& g : link.goals_since(tune_goal_t)) {
          tune.add_goal(g.t, goal_to_rad(tune_axis == 0 ? g.pan : g.tilt, tune_axis == 0 ? gsign.pan : gsign.tilt));
          tune_goal_t = g.t;
        }
        const int d = tune.frame(fr.view.t_sof_ns, raw_ok, raw_e[tune_axis], pipe_s, t_now);
        if (tune.active() && d != 0) {
          la_tx = LinkAim_t{};
          la_tx.seq = la.seq;
          la_tx.mode = LINK_MODE_JOG;
          la_tx.flags = uint8_t(LINK_F_OPERATOR_HOLD | (la.flags & (LINK_F_LASER_ON | LINK_F_ESTOP_CLEAR)));
          const int16_t rc = int16_t(std::lround(d * relay_cfg.rate * kCountsPerRad));
          if (tune_axis == 0) la_tx.rate_pan = rc; else la_tx.rate_tilt = rc;
        } else if (!tune.active()) {
          const RelayResult& r = tune.result();
          char t[256];
          if (!r.ok) {
            std::snprintf(t, sizeof t, "Auto-tune %s stopped: %s", tune_axis == 0 ? "pan" : "tilt", r.why.c_str());
            tune_axis = -1;
          } else {
            tune_res[tune_axis] = r;
            std::snprintf(t, sizeof t, "Auto-tune %s: loop delay %.0f ms (vision %.0f), servo lag %.0f ms, scale %.2f%s -> K %.1f (comp off) / %.1f (comp on)",
                          tune_axis == 0 ? "pan" : "tilt", r.tau_s * 1e3, r.pipe_s * 1e3, r.lag_s * 1e3, r.scale,
                          r.comp_ok() ? "" : " (CHECK: compensation unsafe on this axis)", r.k_off, r.k_on);
            if (tune_axis == 0) {
              tune_axis = 1;
              tune.start(t_now);
              tune_goal_t = t_now;
            } else {
              tune_axis = -1;
              for (int i = 0; i < 2; ++i)
                if (tune_res[i].comp_ok()) comp_lag[i] = tune_res[i].lag_s;
              const bool c_ok = tune_res[0].comp_ok() && tune_res[1].comp_ok();
              if (args.comp && !c_ok) args.comp = false;
              args.k_pan = args.comp ? tune_res[0].k_on : tune_res[0].k_off;
              args.k_tilt = args.comp ? tune_res[1].k_on : tune_res[1].k_off;
              sched.set_rest(std::max(0.0, 0.5 * (tune_res[0].tau_s + tune_res[1].tau_s - tune_res[0].pipe_s - tune_res[1].pipe_s)));
              sched.set_ref();
              gain_dirty = true;
              preview.push_event(event_json("info", t));
              std::snprintf(t, sizeof t, "Auto-tune done: K set to %.1f / %.1f /s (phase margin 60 deg).%s", args.k_pan, args.k_tilt,
                            c_ok ? " Compensation calibrated: turn it on to compare." : " Compensation NOT calibrated (sign/scale check failed).");
            }
          }
          preview.push_event(event_json("info", t));
          if (log.is_open()) log.note(std::string("autotune ") + t);
        }
      }

      // ---- self-motion compensation + feed-forward (Smith-type, needs the STATUS goal history)
      // feed-forward works on its own (comp off: the camera error is sent as is, only the target rate
      // is added); the gimbal signs it needs were confirmed by 20+ Auto-tune runs on 12-07 (scale > 0)
      if (tune_axis < 0 && !args.aim_best && (args.comp || ff_eff > 0) && (la.mode == LINK_MODE_FOLLOW || la.mode == LINK_MODE_PREDICT)) {
        const EstState es = per.estimate(fr.view.t_sof_ns);
        const int64_t t_arr = t_now + int64_t(kUartS * 1e9);
        double gp[2], gr[2], ga[2], dummy, cps[2], dcps;
        const bool ok = es.valid &&
                        link.goal_at(fr.view.t_sof_ns - int64_t(comp_lag[0] * 1e9), &gp[0], &dummy, &cps[0], &dcps) &&
                        link.goal_at(fr.view.t_sof_ns - int64_t(comp_lag[1] * 1e9), &dummy, &gp[1], &dcps, &cps[1]) &&
                        link.goal_at(t_arr, &ga[0], &ga[1]);
        if (ok) {
          const double sg[2] = {gsign.pan, gsign.tilt};
          const double rel[2] = {es.psi, es.theta}, rel_d[2] = {es.psi_d, es.theta_d};
          int16_t* e_out[2] = {&la_tx.err_pan, &la_tx.err_tilt};
          int16_t* r_out[2] = {&la_tx.rate_pan, &la_tx.rate_tilt};
          const bool predict = la.mode == LINK_MODE_PREDICT;
          for (int i = 0; i < 2; ++i) {
            gr[i] = cps[i] * sg[i] / kCountsPerRad;
            CompIn ci;
            ci.rel = rel[i];
            ci.rel_d = rel_d[i];
            ci.g_ref = goal_to_rad(gp[i], sg[i]);
            ci.g_d = gr[i];
            ci.goal_arr = goal_to_rad(ga[i], sg[i]);
            ci.horizon_s = (t_arr - fr.view.t_sof_ns) * 1e-9 + comp_lag[i] + args.link_lead_ms * 1e-3;
            ci.extrap = predict ? 0.5 : 1.0;
            ci.ff = predict ? 0.0 : ff_eff;
            CompOut co = compute_comp(ci);
            // feed-forward from the raw absolute bearing (TargetRate), not from rel_d + g_d (that
            // pair let the gimbal's own acceleration feed back as target motion: swings, 12-08)
            double vt = 0;
            const bool have_rate = trate[i].rate(&vt);
            co.rate = (have_rate && !predict && std::abs(vt) >= kFfDeadband) ? ff_eff * std::clamp(vt, -kFfMax, kFfMax) : 0.0;
            if (args.comp) *e_out[i] = int16_t(std::clamp(std::lround(co.err * kCountsPerRad * LINK_ERR_SCALE), -16L * 700, 16L * 700));
            *r_out[i] = int16_t(std::clamp(std::lround(co.rate * kCountsPerRad), -3400L, 3400L));
          }
          la_tx.flags = uint8_t(la_tx.flags | (args.comp ? LINK_F_SELF_COMP : 0) | (ff_eff > 0 ? LINK_F_RATE_FF : 0));
        }
      }
      // size-proportional hold zone (close objects) with start/stop hysteresis, same rule as the
      // STM32 deadband: an axis at rest starts when |err| leaves frac x box size, a moving axis keeps
      // correcting until |err| < kHoldStopRatio x that zone for kHoldStopDwell frames. A hard zone
      // alone made the gimbal park on the zone edge and toggle there on box jitter.
      // ---- "Best" aim (2026-12-08): estimator OUT of the loop.
      //  1. z = measured camera angle + gimbal angle at the same capture time = target bearing in
      //     the base frame (the gimbal's own motion cancels; sign/scale/lag checked by Auto-tune).
      //  2. alpha-beta on z (heavier smoothing when the box is big / close).
      //  3. error = target predicted to (arrival + servo lag) - goal at arrival; the STM32 removes
      //     its own motion after arrival (SELF_COMP): a Smith predictor, so the vision delay is not
      //     in the loop any more and a model error cannot make it oscillate.
      //  4. feed-forward = ff x the filtered target rate (2 deg/s deadband, 60 deg/s cap, 0 when stale).
      if (args.aim_best && tune_axis < 0 && (la.mode == LINK_MODE_FOLLOW || la.mode == LINK_MODE_PREDICT)) {
        if (per.lock_id() != abs_id) { abs_id = per.lock_id(); for (auto& t : abs_trk) t.reset(); }
        const double alpha = 0.6 - 0.25 * near, beta = 0.2 - 0.14 * near;
        const int64_t t_arr = t_now + int64_t(kUartS * 1e9);
        double gp[2] = {0, 0}, ga[2] = {0, 0};
        const bool have_g = gimbal_at(fr.view.t_sof_ns, &gp[0], &gp[1]) && link.goal_at(t_arr, &ga[0], &ga[1]);
        if (have_g) {
          const double sg[2] = {gsign.pan, gsign.tilt};
          int16_t* e_out[2] = {&la_tx.err_pan, &la_tx.err_tilt};
          int16_t* r_out[2] = {&la_tx.rate_pan, &la_tx.rate_tilt};
          for (int i = 0; i < 2; ++i) {
            if (raw_ok) abs_trk[i].update(fr.view.t_sof_ns, raw_e[i] + goal_to_rad(gp[i], sg[i]), alpha, beta);
            if (!abs_trk[i].ok()) { *e_out[i] = 0; *r_out[i] = 0; continue; }
            const int64_t t_use = args.best_pred ? t_arr + int64_t((comp_lag[i] + args.link_lead_ms * 1e-3) * 1e9)
                                                 : abs_trk[i].t_last();   // C1: no prediction past the last frame
            const double x = abs_trk[i].at(t_use, kFfDeadband, kFfMax, 0.25, 0.15);
            const double v = abs_trk[i].rate(t_now, kFfDeadband, kFfMax, 0.25);
            const double err = x - goal_to_rad(ga[i], sg[i]);
            *e_out[i] = int16_t(std::clamp(std::lround(err * kCountsPerRad * LINK_ERR_SCALE), -16L * 700, 16L * 700));
            *r_out[i] = int16_t(std::clamp(std::lround(ff_eff * v * kCountsPerRad), -3400L, 3400L));
          }
          la_tx.flags = uint8_t((la_tx.flags & ~LINK_F_RATE_FF) | LINK_F_SELF_COMP | (ff_eff > 0 ? LINK_F_RATE_FF : 0));
        }
      } else if (!args.aim_best) {
        abs_id = -1;
      }
      if (tune_axis < 0 && op.mode() == OpMode::AUTO && !op.estopped()) {
        const bool following = la.mode == LINK_MODE_FOLLOW || la.mode == LINK_MODE_PREDICT;
        if (following) t_last_follow = t_now;
        if (!following && t_last_follow && (t_now - t_last_follow) * 1e-9 > kIdleHomeS) {
          la_tx = LinkAim_t{};                                // no target for a while: slow return home
          la_tx.seq = la.seq;
          la_tx.mode = LINK_MODE_HOME;
          la_tx.flags = uint8_t(LINK_F_OPERATOR_HOLD | (la.flags & (LINK_F_LASER_ON | LINK_F_ESTOP_CLEAR)));
        }
      }
      if (tune_axis < 0 && (la_tx.mode == LINK_MODE_FOLLOW || la_tx.mode == LINK_MODE_PREDICT)) {
        // a box cut by the image edge moves as the gimbal turns even if the target does not:
        // correct only half of that axis' error until the whole target is in view again
        if (edge_x) la_tx.err_pan = int16_t(la_tx.err_pan / 2);
        if (edge_y) la_tx.err_tilt = int16_t(la_tx.err_tilt / 2);
      }
      if (tune_axis < 0 && (la_tx.mode == LINK_MODE_FOLLOW || la_tx.mode == LINK_MODE_PREDICT) && args.hold_frac > 0) {
        if (const auto bx = per.target_box()) {
          const double per_px = kCountsPerRad * LINK_ERR_SCALE / std::max(1.0, cam.fx());   // 1/16 count per px
          // Soft and capped (field 2026-12-08): the zone used to grow with the box without limit
          // and to release the whole error at once when the target left it. A phone at 30 cm has a
          // box 2-3x larger than at 60 cm, so the gimbal sat still, then jumped by the full zone ->
          // big swings. Now the zone is at most kHoldCapDeg and only the part of the error beyond
          // it is passed on (no step), like the STM32 deadband.
          const double cap = kHoldCapDeg * M_PI / 180 * kCountsPerRad * LINK_ERR_SCALE;
          auto zone = [&](HoldHyst& h, int16_t& e, double size_px) {
            const double start = std::min(args.hold_frac * size_px * per_px, cap), a = std::abs(double(e));
            const double stop = kHoldStopRatio * start;
            if (!h.moving) {
              if (a > start) { h.moving = true; h.below = 0; }
            } else if (a < stop) {
              if (++h.below >= kHoldStopDwell) { h.moving = false; h.below = 0; }
            } else {
              h.below = 0;
            }
            const double out = h.moving ? std::max(0.0, a - stop) : 0.0;
            e = int16_t(std::lround(e >= 0 ? out : -out));
          };
          zone(hold_pan, la_tx.err_pan, bx->w);
          zone(hold_tilt, la_tx.err_tilt, bx->h);
        } else {
          hold_pan = {}; hold_tilt = {};
        }
      } else {
        hold_pan = {}; hold_tilt = {};
      }
      // gains: on every web change and once a second (the STM32 boots with its own defaults)
      const LinkGain_t* gp = nullptr;
      LinkGain_t gf{};
      // latency schedule (comp off only: with comp the loop no longer sees the vision delay)
      const double fk = ((args.sched && !args.comp) ? sched.factor() : 1.0) * (1.0 - (1.0 - kNearK) * near) *
                        (1.0 - (1.0 - kCloseK) * close_);
      const double d_eff = args.d_ratio * (1.0 - (1.0 - kNearD) * near);
      const double k_eff[2] = {args.k_pan * fk, args.k_tilt * fk};
      if (std::abs(d_eff - d_sent) > 0.1 && now_ns() - t_gain_sent > 200000000LL) gain_dirty = true;
      const bool k_moved = (std::abs(k_eff[0] - k_sent[0]) > 0.05 * k_sent[0] || std::abs(k_eff[1] - k_sent[1]) > 0.05 * k_sent[1]) &&
                           now_ns() - t_gain_sent > 200000000LL;
      if (gain_dirty || k_moved || now_ns() - t_gain_sent > 1000000000LL) {
        auto q = [](double x) { return uint16_t(std::clamp(std::lround(x * LINK_GAIN_SCALE), 0L, 65535L)); };
        const double kpp = k_eff[0] / 941.5, kpt = k_eff[1] / 941.5;
        k_sent[0] = k_eff[0];
        k_sent[1] = k_eff[1];
        gf.seq = gain_seq++;
        gf.kp_pan = q(kpp); gf.kd_pan = q(kpp * d_eff);
        gf.kp_tilt = q(kpt); gf.kd_tilt = q(kpt * d_eff);
        d_sent = d_eff;
        auto db = [](double deg) { return uint8_t(std::clamp(std::lround(deg / 0.0467), 0L, 255L)); };
        gf.db_pan = db(args.db_pan_deg);
        gf.db_tilt = db(args.db_tilt_deg);
        gp = &gf;
        if (log.is_open() && (gain_dirty || k_moved)) {   // K actually in use (incl. latency schedule)
          char t[200];
          std::snprintf(t, sizeof t, "t=%.3f gains k_pan %.2f k_tilt %.2f d %.1f db %.2f/%.2f hold %.0f lead %.0f comp %d ff %.0f sched %d near %.2f box %.1f aim %s posfb %d pred %d",
                        now_ns() * 1e-9, k_eff[0], k_eff[1], d_eff, args.db_pan_deg, args.db_tilt_deg,
                        args.hold_frac * 100.0, args.link_lead_ms, int(args.comp), ff_eff * 100.0, int(args.sched), near, box_deg, args.aim_best ? "best" : args.aim_raw ? "raw" : "filter", int(args.posfb && posfb_used), int(args.best_pred));
          log.note(t);
        }
        gain_dirty = false;
        t_gain_sent = now_ns();
      }
      link.send(la_tx, gp);
      if (log.is_open()) {
        RecLinkTx r{per.aim().t, fr.view.seq, la_tx.seq, la_tx.mode, la_tx.flags, 0, la_tx.err_pan, la_tx.err_tilt, la_tx.rate_pan, la_tx.rate_tilt};
        log.write(RecType::LINK_TX, r);
        const LinkStatusView ls = link.status();
        if (ls.valid && ls.frames != link_rx_logged) {
          link_rx_logged = ls.frames;
          RecLinkRx q{ls.t_ns, ls.s.seq_echo, ls.s.guard, ls.s.flags, 0, ls.s.pan_goal, ls.s.tilt_goal, ls.s.rx_ok, ls.s.rx_err};
          log.write(RecType::LINK_RX, q);
        }
        const UartLink::PosView pv = link.pos_last();
        if (pv.valid && pv.frames != link_pos_logged) {
          link_pos_logged = pv.frames;
          RecLinkPos q{pv.t_rx, pv.p.pan_pos, pv.p.tilt_pos, pv.p.pan_age, pv.p.tilt_age, pv.p.reads_ok, pv.p.reads_fail, pv.p.cnt, 0};
          log.write(RecType::LINK_POS, q);
        }
      }
    }
    const double ms = (now_ns() - t0) * 1e-6;
    proc_max_ms = std::max(proc_max_ms, ms);
    proc_sum_ms += ms;
    if (clip.active()) clip.push(fr.view);
    // ---- web page: events, captures, status (cheap: strings and plane copies only)
    if (want_view && args.preview_port > 0) {
      const int64_t tw = now_ns();
      const TrackState st = per.state();
      if (st != prev_state) {
        preview.push_event(event_json("state", std::string(to_string(prev_state)) + " -> " + to_string(st) +
                                                   (per.lock_id() >= 0 ? "  (track #" + std::to_string(per.lock_id()) + ")" : "")));
        prev_state = st;
      }
      if (st == TrackState::TRACK && per.lock_id() >= 0 && per.lock_id() != last_capture_lock) {
        last_capture_lock = per.lock_id();
        WebCapture cap;
        cap.track_id = per.lock_id();
        cap.t_ns = tw;
        cap.cls = class_name(target_coco);
        if (const MotTrack* k = per.board().find(per.lock_id())) cap.score = k->score;
        if (auto b = per.target_box()) cap.box = *b;
        cap.frame = copy_web_frame(fr.view);
        preview.push_capture(std::move(cap));
      }
      const auto& lb0 = per.last_detections();
      if (lb0.frame_seq != last_det_seq && lb0.t_done_ns > lb0.t_submit_ns) {
        last_det_seq = lb0.frame_seq;
        det_ms = det_ms == 0 ? (lb0.t_done_ns - lb0.t_submit_ns) * 1e-6 : 0.9 * det_ms + 0.1 * (lb0.t_done_ns - lb0.t_submit_ns) * 1e-6;
      }
      if (link.is_open()) {
        const LinkStatusView ls = link.status();
        const bool fresh = ls.valid && tw - ls.t_ns < 300000000LL;
        if (fresh != prev_link_fresh) {
          preview.push_event(event_json(fresh ? "info" : "warn", fresh ? "STM32 link connected" : "STM32 no reply (>0.3 s)"));
          prev_link_fresh = fresh;
        }
        if (fresh && int(ls.s.guard) != prev_guard) {
          preview.push_event(event_json(ls.s.guard == 4 ? "warn" : "info", std::string("STM32 state: ") + guard_name(ls.s.guard)));
          prev_guard = ls.s.guard;
        }
      }
      if (check.t_start && tw - check.t_start > 3000000000LL) {   // connection check result
        const bool cam_ok = n + 1 > check.frames0 + 30;
        const bool det_ok = per.stats().det_batches > check.batches0;
        const LinkStatusView ls = link.status();
        const bool link_ok = link.is_open() && ls.valid && tw - ls.t_ns < 300000000LL;
        const bool ping = link_ok && (ls.s.flags & LINK_S_PING_DONE);
        char j[512];
        std::snprintf(j, sizeof j,
                      "{\"type\":\"selfcheck\",\"camera\":%s,\"detector\":%s,\"link\":\"%s\",\"pan\":\"%s\",\"tilt\":\"%s\","
                      "\"web\":true}",
                      cam_ok ? "true" : "false", det_ok ? "true" : "false",
                      !link.is_open() ? "off" : link_ok ? "ok" : "silent",
                      !ping ? "unknown" : (ls.s.flags & LINK_S_PAN_PING_OK) ? "ok" : "no answer",
                      !ping ? "unknown" : (ls.s.flags & LINK_S_TILT_PING_OK) ? "ok" : "no answer");
        preview.push_event(j);
        check = SelfCheck{};
      }
    }
    {
      const int64_t t = now_ns();
      if (t_prev_frame) last_fps = 0.9 * last_fps + 0.1 * (1e9 / std::max<int64_t>(1, t - t_prev_frame));
      t_prev_frame = t;
      last_proc = 0.9 * last_proc + 0.1 * ms;
      // live preview at a low rate: only a small luma copy happens on this thread
      const bool view_due = want_view && t - t_preview >= 1000000000LL / std::max(1, args.preview_fps);
      const bool rec_due = !args.record.empty() && fr.view.seq % uint32_t(std::max(1, cfg.cam.fps / 30)) == 0;
      if (view_due || rec_due) {
        if (view_due) t_preview = t;
        cv::Mat gray;
        float scale = 1.f;
        if (fr.view.lo_y) {
          gray = cv::Mat(fr.view.lo_h, fr.view.lo_w, CV_8UC1, const_cast<uint8_t*>(fr.view.lo_y), fr.view.lo_stride);
          scale = float(fr.view.lo_w) / float(fr.view.main_w);
        } else {
          const cv::Mat y(fr.view.main_h, fr.view.main_w, CV_8UC1, const_cast<uint8_t*>(fr.view.main_y), fr.view.main_stride);
          cv::resize(y, gray, cv::Size(), 0.5, 0.5, cv::INTER_AREA);
          scale = 0.5f;
        }
        PreviewOverlay ov;
        ov.state = per.state();
        if (auto b = per.target_box()) { ov.has_target = true; ov.target = *b; }
        const auto& lb = per.last_detections();
        ov.dets = lb.dets;
        ov.det_crop = lb.crop;
        ov.scale = scale;
        ov.fps = last_fps;
        ov.proc_ms = last_proc;
        ov.seq = fr.view.seq;
        for (const auto& k : per.board().tracks())
          ov.tracks.push_back({k.id, k.st, k.box(), k.priority, k.id == per.lock_id(), k.id == per.designated_id()});
        ov.aim_mode = per.aim().mode;
        ov.aim_reasons = per.aim().reasons;
        ov.hint_dx = per.aim().hint_dx;
        ov.hint_dy = per.aim().hint_dy;
        ov.qflags = per.quality_flags();
        if (args.preview_view == "stack") {   // buffer headers only; the template is small and cloned
          ov.det_seq = lb.frame_seq;
          ov.det_in = per.det_input();
          ov.ncc = per.ncc_debug();
          ov.ncc.tmpl = ov.ncc.tmpl.clone();
        }
        const EstState e = per.estimate(fr.view.t_sof_ns);
        if (e.valid) {
          ov.est_valid = true;
          ov.psi_deg = deg(e.psi); ov.theta_deg = deg(e.theta);
          ov.rate_psi = deg(e.psi_d); ov.rate_theta = deg(e.theta_d);
          ov.range_m = e.range_m;
        }
        if (view_due && args.preview_port > 0) {
          preview.publish_frame(copy_web_frame(fr.view), ov);
          std::string j;
          j.reserve(2048);
          char b[900];
          const int64_t tw = now_ns();
          std::snprintf(b, sizeof b,
                        "{\"type\":\"status\",\"t\":%.3f,\"frame\":%u,\"fps\":%.1f,\"proc_ms\":%.2f,\"det_ms\":%.1f,"
                        "\"drop\":%llu,\"state\":\"%s\",\"lock\":%d,\"designated\":%d,\"cls\":\"%s\",\"aim\":\"%s\","
                        "\"aim_text\":\"%s\",\"quality\":%u,\"img\":{\"w\":%d,\"h\":%d,\"scale\":%.5f},",
                        tw * 1e-9, fr.view.seq, last_fps, last_proc, det_ms, (unsigned long long)dropped, to_string(per.state()),
                        per.lock_id(), per.designated_id(), class_name(target_coco), to_string(per.aim().mode),
                        web::json_escape(to_string(per.aim().mode)).c_str(), unsigned(per.quality_flags()), gray.cols, gray.rows, scale);
          j += b;
          const EstState e2 = per.estimate(fr.view.t_sof_ns);
          if (e2.valid && per.lock_id() >= 0) {
            const auto tb = per.target_box();
            std::snprintf(b, sizeof b,
                          "\"target\":{\"id\":%d,\"psi\":%.3f,\"theta\":%.3f,\"psi_d\":%.2f,\"theta_d\":%.2f,\"range\":%.2f,"
                          "\"u\":%.1f,\"v\":%.1f,\"w\":%.1f,\"h\":%.1f},",
                          per.lock_id(), deg(e2.psi), deg(e2.theta), deg(e2.psi_d), deg(e2.theta_d), e2.range_m,
                          tb ? tb->cx() : 0.f, tb ? tb->cy() : 0.f, tb ? tb->w : 0.f, tb ? tb->h : 0.f);
            j += b;
          } else {
            j += "\"target\":null,";
          }
          j += "\"tracks\":[";
          bool first = true;
          for (const auto& k : per.board().tracks()) {
            if (k.st == MotState::LOST) continue;
            const RectF bx = k.box();
            std::snprintf(b, sizeof b,
                          "%s{\"id\":%d,\"st\":\"%s\",\"prio\":%.2f,\"score\":%.2f,\"lock\":%s,\"stopped\":%s,"
                          "\"u\":%.0f,\"v\":%.0f,\"w\":%.0f,\"h\":%.0f}",
                          first ? "" : ",", k.id, to_string(k.st), k.priority, k.score, k.id == per.lock_id() ? "true" : "false",
                          per.board().excluded(k.id) ? "true" : "false", bx.cx(), bx.cy(), bx.w, bx.h);
            j += b;
            first = false;
          }
          j += "],\"stopped\":[";
          first = true;
          for (int id : per.board().excluded_ids()) { j += (first ? "" : ",") + std::to_string(id); first = false; }
          std::snprintf(b, sizeof b, "],\"op\":{\"mode\":\"%s\",\"activity\":\"%s\",\"estop\":%s,\"laser\":%s,\"preferred\":%d,\"jog_dps\":%.0f,"
                        "\"thr_acq\":%.2f,\"thr_trk\":%.2f,\"lock_on\":%s,"
                        "\"k_pan\":%.1f,\"k_tilt\":%.1f,\"d\":%.1f,\"lead_ms\":%.0f,\"db_pan\":%.2f,\"db_tilt\":%.2f,\"hold\":%.0f,"
                        "\"cam_manual\":%s,\"exp_us\":%d,\"gain\":%.1f},",
                        to_string(op.mode()), op.activity(tw), op.estopped() ? "true" : "false", op.laser() ? "true" : "false",
                        per.board().preferred(), args.jog_dps, per.thr_acquire(), per.thr_track(), per.lock_on() ? "true" : "false",
                        args.k_pan, args.k_tilt, args.d_ratio, args.link_lead_ms, args.db_pan_deg, args.db_tilt_deg, args.hold_frac * 100.0,
                        per.camera_manual() ? "true" : "false", per.camera_exposure_us(), per.camera_gain());
          j += b;
          {
            auto res = [](const RelayResult& r) {
              char x[200];
              std::snprintf(x, sizeof x, "{\"ok\":%s,\"comp_ok\":%s,\"tau_ms\":%.0f,\"lag_ms\":%.0f,\"scale\":%.2f,\"k_off\":%.1f,\"k_on\":%.1f}",
                            r.ok ? "true" : "false", r.comp_ok() ? "true" : "false", r.tau_s * 1e3, r.lag_s * 1e3, r.scale, r.k_off, r.k_on);
              return std::string(x);
            };
            std::snprintf(b, sizeof b,
                          "\"ctl\":{\"aim_raw\":%s,\"aim_best\":%s,\"comp\":%s,\"ff\":%.0f,\"sched\":%s,\"k_eff_pan\":%.2f,\"k_eff_tilt\":%.2f,\"pipe_ms\":%.1f,"
                          "\"tau_ms\":%.1f,\"posfb\":%s,\"pred\":%s,\"tune\":\"%s\",\"rms_pan\":%.3f,\"rms_tilt\":%.3f,\"near\":%.2f,\"box_deg\":%.1f,\"res\":[",
                          args.aim_raw ? "true" : "false", args.aim_best ? "true" : "false", args.comp ? "true" : "false", args.ff * 100.0, args.sched ? "true" : "false", k_sent[0], k_sent[1],
                          sched.pipe_s() * 1e3, sched.tau_s() * 1e3, posfb_used ? "true" : "false", args.best_pred ? "true" : "false", tune_axis == 0 ? "pan" : tune_axis == 1 ? "tilt" : "idle",
                          std::sqrt(ms_err[0]) * 180 / M_PI, std::sqrt(ms_err[1]) * 180 / M_PI, near, box_deg);
            j += b;
            j += res(tune_res[0]) + "," + res(tune_res[1]) + "]},";
          }
          {   // Stage 2 (los5 firmware): levelling state, platform tilt, legs
            const UartLink::S2View v = link.s2_last();
            if (v.valid && tw - v.t_rx < 1000000000LL) {
              static const char* const kS2State[] = {"OFF", "RECOVER", "RAMP_IN", "NEUTRAL", "RUN", "RAMP_OUT", "ESTOP"};
              static const char* const kS2Fault[] = {"none", "imu stale", "ik", "low voltage", "over temperature", "overload",
                                                     "servo error bits", "status reads failing", "crank out of range", "legs not answering"};
              const bool legs = v.legs_valid && tw - v.t_legs < 2000000000LL;
              std::snprintf(b, sizeof b,
                            "\"s2\":{\"state\":\"%s\",\"fault\":\"%s\",\"level\":%s,\"imu_fresh\":%s,\"imu_wait\":%s,\"sat\":%s,"
                            "\"base_over\":%s,\"imu_drops\":%u,\"tilt_r\":%.2f,\"tilt_p\":%.2f,\"u_r\":%.2f,\"u_p\":%.2f,"
                            "\"legs\":%s,\"temp\":[%u,%u,%u],\"volt\":%.1f,\"load\":%u,\"imu_age\":%u,\"imu_rec\":%u,"
                            "\"auto_n\":%u,\"last_fault\":\"%s\",\"auto\":%s,\"gaveup\":%s,\"imu_ok\":%s,\"rd_fail\":%u,\"isr_us\":%u},",
                            v.s.state < 7 ? kS2State[v.s.state] : "?", v.s.fault < 10 ? kS2Fault[v.s.fault] : "?",
                            (v.s.flags & 1) ? "true" : "false", (v.s.flags & 2) ? "true" : "false", (v.s.flags & 32) ? "true" : "false",
                            (v.s.flags & 8) ? "true" : "false", (v.s.flags & 16) ? "true" : "false", unsigned(v.s.imu_drops),
                            v.s.tilt_r * 0.01, v.s.tilt_p * 0.01, v.s.u_r * 0.01, v.s.u_p * 0.01, legs ? "true" : "false",
                            unsigned(v.legs.temp[0]), unsigned(v.legs.temp[1]), unsigned(v.legs.temp[2]), v.legs.volt_min_dv * 0.1,
                            unsigned(v.legs.load_max_pct), unsigned(v.legs.imu_age_ms), unsigned(v.legs.imu_recoveries),
                            unsigned(v.legs.auto_restarts), kS2Fault[(v.legs.diag & 0x0F) < 10 ? (v.legs.diag & 0x0F) : 0],
                            (v.legs.diag & 0x10) ? "true" : "false", (v.legs.diag & 0x20) ? "true" : "false",
                            (v.legs.diag & 0x40) ? "true" : "false", unsigned(v.legs.read_fail), unsigned(v.legs.isr_max_10us) * 10u);
              j += b;
            } else {
              j += "\"s2\":null,";
            }
          }
          if (link.is_open()) {
            const LinkStatusView ls = link.status();
            const bool fresh = ls.valid && tw - ls.t_ns < 300000000LL;
            std::snprintf(b, sizeof b,
                          "\"link\":{\"open\":true,\"fresh\":%s,\"guard\":\"%s\",\"laser\":%s,\"flags\":%u,\"pan_deg\":%.2f,\"tilt_deg\":%.2f,"
                          "\"pan_goal\":%u,\"tilt_goal\":%u,\"rx_ok\":%u,\"rx_err\":%u,\"sent\":%llu,\"werr\":%llu,\"crc_err\":%u}}",
                          fresh ? "true" : "false", ls.valid ? guard_name(ls.s.guard) : "-",
                          (fresh && ls.s.laser) ? "true" : "false", unsigned(ls.s.flags),
                          goal_deg(ls.s.pan_goal, LINK_PAN_HOME), goal_deg(ls.s.tilt_goal, LINK_TILT_HOME), ls.s.pan_goal, ls.s.tilt_goal, ls.s.rx_ok, ls.s.rx_err,
                          (unsigned long long)link.sent(), (unsigned long long)link.write_errors(), ls.crc_err);
            j += b;
          } else {
            j += "\"link\":{\"open\":false}}";
          }
          preview.set_status(std::move(j));
        } else if (view_due) {
          preview.publish(gray, ov);
        }
        if (rec_due) {   // demo recording: rendered on this thread (not for live camera runs)
          char fn[64];
          std::snprintf(fn, sizeof fn, "/f_%05d.jpg", n_rec++);
          cv::imwrite(args.record + fn, render_preview(gray, ov, args.preview_view == "stack", 0));
        }
      }
    }
    if (synth && log.is_open()) {
      if (auto tr = synth->truth(fr.view.seq)) {
        RecTruth rt{tr->t_ns, fr.view.seq, tr->box.cx(), tr->box.cy(), tr->box.w, tr->box.h, uint8_t(tr->visible), {0, 0, 0}};
        log.write(RecType::TRUTH, rt);
      }
      const auto all = synth->truth_all(fr.view.seq);
      for (size_t o = 1; o < all.size(); ++o) {
        const auto& tr = all[o];
        RecTruth2 rt{tr.t_ns, fr.view.seq, int32_t(o), tr.box.cx(), tr.box.cy(), tr.box.w, tr.box.h, uint8_t(tr.visible), {0, 0, 0}};
        log.write(RecType::TRUTH2, rt);
      }
    }
    src->release(fr, c);
    ++n;

    if (args.print_every > 0 && n % uint64_t(args.print_every) == 0) {
      const int64_t t = now_ns();
      const double fps = args.print_every / ((t - t_print) * 1e-9);
      t_print = t;
      int64_t t_est = fr.view.t_sof_ns;
      if (synth) if (auto tr = synth->truth(fr.view.seq)) t_est = tr->t_ns;
      const EstState e = per.estimate(t_est);
      const auto& st = per.stats();
      std::fprintf(stderr, "#%6llu %-7s fps %6.1f  proc avg %.2f max %.2f ms  drop %llu  det sub %llu done %llu fly %d",
                   (unsigned long long)n, to_string(per.state()), fps, proc_sum_ms / args.print_every, proc_max_ms,
                   (unsigned long long)dropped, (unsigned long long)st.det_submitted,
                   (unsigned long long)st.det_batches, det ? det->in_flight() : 0);
      const auto& lb = per.last_detections();
      float best_phone = 0;
      for (const auto& d : lb.dets) if (d.cls == ObjClass::Phone) best_phone = std::max(best_phone, d.score);
      if (best_phone > 0) std::fprintf(stderr, "  phone %.2f", best_phone);
      if (e.valid)
        std::fprintf(stderr, "  psi %+7.3f th %+7.3f deg  rate %+6.1f %+6.1f deg/s  R %.1f m", deg(e.psi), deg(e.theta),
                     deg(e.psi_d), deg(e.theta_d), e.range_m);
      if (link.is_open()) {
        static const char* kGuard[] = {"RUN", "HOLD", "TORQUE_OFF", "RAMP", "ESTOP", "?"};
        const LinkStatusView ls = link.status();
        if (ls.valid && now_ns() - ls.t_ns < 200000000LL)
          std::fprintf(stderr, "  stm32 %s pan %u tilt %u rx ok/err %u/%u%s", kGuard[std::min<int>(ls.s.guard, 5)],
                       ls.s.pan_goal, ls.s.tilt_goal, ls.s.rx_ok, ls.s.rx_err,
                       (ls.s.flags & (LINK_S_ESTOP_B1 | LINK_S_ESTOP_SW)) ? " ESTOP" : "");
        else
          std::fprintf(stderr, "  stm32 silent");
      }
      if (synth) {
        if (auto tr = synth->truth(fr.view.seq); tr && tr->visible) {
          const Los g = cam.pixel_to_los(tr->box.cx(), tr->box.cy(), 0, 0, 0);
          if (e.valid)
            std::fprintf(stderr, "  err %.3f mrad", 1e3 * std::hypot(e.psi - g.psi, e.theta - g.theta));
        }
      }
      std::fprintf(stderr, "\n");
      proc_sum_ms = 0;
      proc_max_ms = 0;
    }
    if (args.frames > 0 && n >= uint64_t(args.frames)) break;
  }
  std::cerr << "stopping...\n";
  if (link.is_open()) {   // last word to the STM32: hold where you are
    LinkAim_t h{};
    h.seq = link_seq++;
    for (int i = 0; i < 3; ++i) link.send(h);
    usleep(20000);
    std::fprintf(stderr, "STM32 link: AIM sent %llu  write errors %llu  stale flushes %llu  STATUS received %u (crc err %u)\n",
                 (unsigned long long)link.sent(), (unsigned long long)link.write_errors(),
                 (unsigned long long)link.stale_flushes(), link.status().frames, link.status().crc_err);
    link.close();
  }
  preview.stop();
  src->stop();
  if (clip.active()) {
    std::cerr << (clip.save(cfg.rt.clip_path) ? "clip saved: " : "clip save FAILED: ") << cfg.rt.clip_path << "\n";
  }
  log.close();
  const auto& s = per.stats();
  std::fprintf(stderr,
               "frames %llu  ncc ok/fail %llu/%llu  det batches %llu submitted %llu rejected %llu  gated-out %llu  "
               "template reinit %llu  stale det %llu  log drops %llu\n",
               (unsigned long long)s.frames, (unsigned long long)s.ncc_ok, (unsigned long long)s.ncc_fail,
               (unsigned long long)s.det_batches, (unsigned long long)s.det_submitted, (unsigned long long)s.det_rejected,
               (unsigned long long)s.meas_gated_out, (unsigned long long)s.template_reinit,
               (unsigned long long)s.stale_det, (unsigned long long)log.dropped());
  const auto& v = per.scenario_stats();
  std::fprintf(stderr,
               "v4: track ids %d  other-target skipped %llu  size-jump rejected %llu  re-anchor blocked %llu  "
               "lock re-pointed %llu  ambiguity events %llu  aim FOLLOW/PREDICT/HOLD %llu/%llu/%llu  bad-image frames %llu\n",
               per.board().next_id() - 1, (unsigned long long)v.other_target_skipped, (unsigned long long)v.size_jump_rejected,
               (unsigned long long)v.reanchor_blocked, (unsigned long long)v.lock_repointed,
               (unsigned long long)per.board().id_switch_guards(), (unsigned long long)v.aim_follow_frames,
               (unsigned long long)v.aim_predict_frames, (unsigned long long)v.aim_hold_frames,
               (unsigned long long)v.quality_bad_frames);
  return 0;
}
