#!/usr/bin/env python3
"""Stage 1 experiment report from one run log (.rlog): how well the gimbal follows the target.

    python3 exp_report.py run.rlog [-o run.png] [--lag-ms 30]

Uses only the log (no ground truth needed): target direction = camera angle of the target (MEAS) +
gimbal angle at the capture time (STATUS goal positions, shifted by the servo lag). With a still
camera base this is the target's absolute bearing, so the same numbers come out of a hand-moved
phone, a monitor target (STAGE1_EXPERIMENT.md) or anything else.

Per axis:
  moving   RMS camera error while the target moves (> 5 deg/s), mean lag [deg and ms]
  stops    every stop of a moving target: overshoot (how far the gimbal ran past) and settling time
           (to within 0.5 deg for 0.3 s, counted from the moment the stop is detected)
  still    RMS camera error and gimbal jitter while the target is still (hunting)
Settings in force (K, compensation, feed-forward) are read from the log notes.
"""
import argparse
import re
import sys

import numpy as np

from rcws_log import read_log
from track_plot import los_from_pixel

CPR = 4096 / (2 * np.pi)          # servo counts per rad
SIGN = {"pan": +1.0, "tilt": -1.0}  # goal counts -> angle (+right / +up), as rpi control/servo_comp
F_SELF_COMP, F_RATE_FF = 0x20, 0x10
DEG = np.pi / 180


def axis_series(log, lag_s, t_from=None, t_to=None):
    m = log["meas"]
    m = m[m["accepted"] == 1]
    tx = log["link_tx"]
    if len(tx):   # only frames the STM32 was following (not auto-tune jog, hold, manual)
        k = np.clip(np.searchsorted(tx["t"], m["t_cap"]) - 1, 0, len(tx) - 1)
        m = m[(tx["mode"][k] == 1) | (tx["mode"][k] == 2)]
    if t_from is not None:
        m = m[(m["t_cap"] >= t_from) & (m["t_cap"] < t_to)]
    rx = log["link_rx"]
    if len(m) < 20 or len(rx) < 20:
        return None
    psi, theta = los_from_pixel(m["u"].astype(float), m["v"].astype(float), log["config"])
    t = m["t_cap"].astype(np.int64)
    t_rx = rx["t"].astype(np.int64) - 2_000_000            # STATUS sampled ~2 ms before receipt
    out = {}
    for ax, rel in (("pan", psi), ("tilt", theta)):
        goal = rx["pan_goal" if ax == "pan" else "tilt_goal"].astype(float)
        g = (goal - 2048.0) * SIGN[ax] / CPR
        g_at = lambda tt: np.interp(tt - lag_s * 1e9, t_rx, g)
        tg = np.arange(t_rx[0], t_rx[-1], 5_000_000)         # gimbal on a 5 ms grid
        out[ax] = dict(t=t, rel=rel, abs=rel + g_at(t), tg=tg, g=g_at(tg))
    return out


def smooth_rate(t, x, win_s=0.1):
    v = np.zeros_like(x)
    ts = t * 1e-9
    j = 0
    for i in range(len(x)):
        while ts[i] - ts[j] > win_s:
            j += 1
        if i > j:
            v[i] = (x[i] - x[j]) / (ts[i] - ts[j])
    return v


def analyse(s, v_move=5 * DEG, v_still=1.5 * DEG):
    t, rel, ab = s["t"], s["rel"], s["abs"]
    ts = t * 1e-9
    ab_f = np.convolve(ab, np.ones(3) / 3, mode="same")
    v = smooth_rate(t, ab_f)
    moving = np.abs(v) > v_move
    still = np.abs(v) < v_still
    r = {}
    if moving.sum() > 5:
        r["move_rms_deg"] = float(np.sqrt(np.mean(rel[moving] ** 2)) / DEG)
        lag = rel[moving] * np.sign(v[moving])                 # + = gimbal behind the target
        r["move_lag_deg"] = float(np.mean(lag) / DEG)
        r["move_lag_ms"] = float(np.mean(lag / np.abs(v[moving])) * 1e3)
        r["move_speed_dps"] = float(np.mean(np.abs(v[moving])) / DEG)
    if still.sum() > 5:
        r["still_rms_deg"] = float(np.sqrt(np.mean(rel[still] ** 2)) / DEG)
    # stops: >= 0.3 s of motion faster than 8 deg/s, then >= 0.4 s still
    stops = []
    i = 0
    n = len(t)
    while i < n:
        if not still[i]:
            i += 1
            continue
        k = i
        while k < n and still[k]:
            k += 1
        if ts[min(k, n - 1)] - ts[i] >= 0.4:
            pre = (ts > ts[i] - 0.3) & (ts < ts[i])
            if pre.sum() >= 3 and np.mean(np.abs(v[pre])) > 8 * DEG:
                d = np.sign(np.mean(v[pre]))
                target = float(np.median(ab[i:k]))
                tg, g = s["tg"], s["g"]
                win = (tg >= t[i]) & (tg <= min(t[min(k, n - 1)], t[i] + 1.5e9))
                if win.sum() > 10:
                    over = max(0.0, float(np.max(d * (g[win] - target))))
                    err = np.abs(g[win] - target)
                    tw = tg[win] * 1e-9
                    settle = None
                    for q in range(len(tw)):
                        ok = (tw >= tw[q]) & (tw <= tw[q] + 0.3)
                        if tw[-1] - tw[q] >= 0.3 and np.all(err[ok] < 0.5 * DEG):
                            settle = tw[q] - ts[i]
                            break
                    stops.append(dict(t=ts[i] - ts[0], speed=float(np.mean(np.abs(v[pre])) / DEG),
                                      over=over / DEG, settle=settle))
        i = k
    r["stops"] = stops
    # hunting: gimbal motion while the target has been still for > 1 s (after settling)
    sd = []
    i = 0
    while i < n:
        if not still[i]:
            i += 1
            continue
        k = i
        while k < n and still[k]:
            k += 1
        a, b = ts[i] + 1.0, ts[min(k, n - 1)]
        if b - a >= 0.5:
            w = (s["tg"] * 1e-9 >= a) & (s["tg"] * 1e-9 <= b)
            if w.sum() > 10:
                sd.append(np.std(s["g"][w]))
        i = k
    if sd:
        r["still_jitter_deg"] = float(np.mean(sd) / DEG)
    return r, v


def settings(log):
    notes = log["notes"]
    gains = [n for n in notes if " gains " in n]
    tx = log["link_tx"]
    fol = tx[(tx["mode"] == 1) | (tx["mode"] == 2)]
    comp = float(np.mean((fol["flags"] & F_SELF_COMP) > 0)) if len(fol) else 0.0
    ff = float(np.mean((fol["flags"] & F_RATE_FF) > 0)) if len(fol) else 0.0
    return gains, comp, ff, [n for n in notes if n.startswith("autotune")]


def segments(log, min_s=8.0):
    """Split the run where the operator changed the settings (gains notes): one condition per segment."""
    pat = re.compile(r"t=([\d.]+) gains k_pan ([\d.]+) k_tilt ([\d.]+) d ([\d.]+) db ([\d.]+)/([\d.]+) hold (\d+) lead (\d+) comp (\d) ff (\d+)")
    pts = []
    for n in log["notes"]:
        q = pat.match(n)
        if q:
            v = [float(x) for x in q.groups()]
            pts.append((int(v[0] * 1e9), v[1:]))
    if not pts:
        return []
    def differs(a, b):
        ka = any(abs(a[i] - b[i]) > 0.15 * max(b[i], 0.1) for i in (0, 1))
        return ka or any(abs(a[i] - b[i]) > 1e-6 for i in range(2, len(a)))
    keep = [pts[0]]
    for p in pts[1:]:
        if differs(p[1], keep[-1][1]):
            keep.append(p)
    t_end = int(log["meas"]["t_cap"][-1]) + 1 if len(log["meas"]) else keep[-1][0] + 1
    out = []
    for i, (t, v) in enumerate(keep):
        t2 = keep[i + 1][0] if i + 1 < len(keep) else t_end
        if (t2 - t) * 1e-9 >= min_s:
            lab = f"K {v[0]:.1f}/{v[1]:.1f}  D {v[2]:.1f}  hold {v[5]:.0f}%  lead {v[6]:.0f} ms  comp {'ON' if v[7] else 'off'}  ff {v[8]:.0f}%"
            out.append((t, t2, lab))
    return out


def report(log, args, t_from=None, t_to=None, title=""):
    ser = axis_series(log, args.lag_ms * 1e-3, t_from, t_to)
    if ser is None:
        print(f"\n=== {title}: too little tracking data")
        return
    print(f"\n=== {title}")
    for ax in ("pan", "tilt"):
        r, v = analyse(ser[ax])
        line = f"[{ax:4}]"
        if "move_rms_deg" in r:
            line += f" moving {r['move_speed_dps']:.0f} deg/s: RMS {r['move_rms_deg']:.2f} deg, lag {r['move_lag_ms']:.0f} ms"
        if r["stops"]:
            ov = [s_["over"] for s_ in r["stops"]]
            st = [s_["settle"] for s_ in r["stops"] if s_["settle"] is not None]
            line += f" | stops {len(ov)}: overshoot {np.mean(ov):.2f} (max {np.max(ov):.2f}) deg, settle {np.mean(st) if st else float('nan'):.2f} s"
        if "still_jitter_deg" in r:
            line += f" | still wander {r['still_jitter_deg']:.3f} deg"
        print(line)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("log")
    ap.add_argument("-o", "--out", default=None, help="PNG plot")
    ap.add_argument("--lag-ms", type=float, default=30.0, help="goal -> image lag (Auto-tune 'servo lag')")
    ap.add_argument("--split", action="store_true", help="one report per condition (settings changed on the web page)")
    a = ap.parse_args()
    log = read_log(a.log)
    if a.split:
        segs = segments(log)
        if not segs:
            print("no settings notes in this log (older build?): reporting the whole run")
        for t1, t2, lab in segs:
            report(log, a, t1, t2, f"{(t1 - segs[0][0]) * 1e-9:6.0f}-{(t2 - segs[0][0]) * 1e-9:.0f} s  {lab}")
        if segs:
            return 0
    gains, comp, ff, tunes = settings(log)
    print(f"# {a.log}")
    print(f"settings: compensation on in {comp * 100:.0f} % of follow frames, feed-forward in {ff * 100:.0f} %")
    for g in gains[-3:]:
        print("  " + g)
    for tline in tunes:
        print("  " + tline)
    ser = axis_series(log, a.lag_ms * 1e-3)
    if ser is None:
        raise SystemExit("log needs accepted measurements and STATUS frames (run with the STM32 link)")
    res = {}
    for ax in ("pan", "tilt"):
        r, v = analyse(ser[ax])
        res[ax] = (r, v)
        print(f"\n[{ax}]")
        if "move_rms_deg" in r:
            print(f"  moving  ({r['move_speed_dps']:.0f} deg/s avg): RMS error {r['move_rms_deg']:.2f} deg, "
                  f"lag {r['move_lag_deg']:.2f} deg = {r['move_lag_ms']:.0f} ms")
        else:
            print("  moving  : no motion on this axis")
        if "still_rms_deg" in r:
            print(f"  still   : RMS error {r['still_rms_deg']:.2f} deg, gimbal wander (std, after 1 s) {r.get('still_jitter_deg', 0):.3f} deg")
        if r["stops"]:
            ov = [s_["over"] for s_ in r["stops"]]
            st = [s_["settle"] for s_ in r["stops"] if s_["settle"] is not None]
            print(f"  stops   : {len(ov)}  overshoot mean {np.mean(ov):.2f} / max {np.max(ov):.2f} deg, "
                  f"settle mean {np.mean(st) if st else float('nan'):.2f} s ({len(st)}/{len(ov)} settled)")
            for s_ in r["stops"]:
                se = f"{s_['settle']:.2f} s" if s_["settle"] is not None else "not settled"
                print(f"    t {s_['t']:6.1f} s  from {s_['speed']:4.0f} deg/s  overshoot {s_['over']:.2f} deg  settle {se}")
    if a.out:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
        fig, axs = plt.subplots(4, 1, figsize=(12, 10), sharex=True)
        t0 = ser["pan"]["t"][0]
        for k, ax in enumerate(("pan", "tilt")):
            s = ser[ax]
            axs[2 * k].plot((s["t"] - t0) * 1e-9, s["abs"] / DEG, ".", ms=3, label="target")
            axs[2 * k].plot((s["tg"] - t0) * 1e-9, s["g"] / DEG, "-", lw=1, label="gimbal")
            for s_ in res[ax][0]["stops"]:
                axs[2 * k].axvline(s_["t"] + (s["t"][0] - t0) * 1e-9, color="r", lw=0.5)
            axs[2 * k].set_ylabel(f"{ax} [deg]")
            axs[2 * k].legend(loc="upper right")
            axs[2 * k + 1].plot((s["t"] - t0) * 1e-9, s["rel"] / DEG, ".", ms=2)
            axs[2 * k + 1].axhline(0, color="k", lw=0.5)
            axs[2 * k + 1].set_ylabel(f"{ax} cam err [deg]")
        axs[-1].set_xlabel("time [s]")
        fig.tight_layout()
        fig.savefig(a.out, dpi=110)
        print(f"\nplot: {a.out}")


if __name__ == "__main__":
    sys.exit(main())
