#!/usr/bin/env python3
"""Stage 1 experiment report from one run log (.rlog): how well the gimbal follows the target.

    python exp_report.py run.rlog [-o run.png] [--lag-ms 45]

No ground truth needed: target bearing = camera angle of the target (MEAS) + gimbal angle at the
capture time (STATUS goal positions, shifted by the servo lag measured by Auto-tune). With a still
camera base this is the target's absolute bearing, for a hand-moved phone or the monitor target.

The run is split into conditions at every web command that changes the control (compensation,
feed-forward, schedule, K / D / hold / lead, auto-tune). For each condition and each moving axis:
  ramps   steady lag while the target moves at > 10 deg/s (deg and ms; a type-1 loop lags v/K)
  stops   overshoot (how far the gimbal ran past the stopped target) and settling time
          (|gimbal - target| < 0.5 deg for 0.3 s, from the moment the target stopped)
Only stops after which the target stays measured for 0.6 s are used (a target that leaves the
camera view, e.g. a monitor target driven past the screen edge, is not counted as a stop).
"""
import argparse
import re
import sys

import numpy as np

from rcws_log import read_log
from track_plot import los_from_pixel

CPR = 4096 / (2 * np.pi)            # servo counts per rad
SIGN = {"pan": +1.0, "tilt": -1.0}   # goal counts -> angle (+right / +up), as rpi control/servo_comp
DEG = np.pi / 180
CMD = re.compile(r"t=([\d.]+) cmd (ctl|tune|autotune): (.*)")
GAINS = re.compile(r"t=([\d.]+) gains k_pan ([\d.]+) k_tilt ([\d.]+) d ([\d.]+) db [\d./]+ hold (\d+) lead (\d+) comp (\d) ff (\d+) sched (\d)")


def medfilt(x, k=5):
    if len(x) < k:
        return x.copy()
    p = k // 2
    xp = np.pad(x, p, mode="edge")
    return np.median(np.lib.stride_tricks.sliding_window_view(xp, k), axis=1)


def conditions(log, t_first, t_last, min_s=8.0):
    """Condition boundaries = control commands from the web page. Label = settings in force (last
    gains note and last ctl command inside the condition)."""
    cuts = [t_first]
    for n in log["notes"]:
        q = CMD.match(n)
        if q:
            cuts.append(int(float(q.group(1)) * 1e9))
    cuts = sorted(set(c for c in cuts if t_first <= c < t_last)) + [t_last]
    gains = [(int(float(q.group(1)) * 1e9), q.groups()[1:]) for q in map(GAINS.match, log["notes"]) if q]
    ctl = [(int(float(q.group(1)) * 1e9), q.group(3)) for q in map(CMD.match, log["notes"]) if q and q.group(2) == "ctl"]
    out = []
    for a, b in zip(cuts[:-1], cuts[1:]):
        if (b - a) * 1e-9 < min_s:
            continue
        g = [v for t, v in gains if t < b]
        c = [v for t, v in ctl if t < b]
        lab = ""
        if g:
            kp, kt, d, hold, lead, comp, ff, sch = g[-1]
            lab = f"K {float(kp):.1f}/{float(kt):.1f}  D {float(d):.0f}  hold {hold}%  lead {lead}  comp {'ON' if comp == '1' else 'off'}"
        if c:
            q = re.search(r"feed-forward (\d+) %", c[-1])
            lab += f"  ff {q.group(1) if q else '?'}%"
            q = re.search(r"latency schedule (\w+)", c[-1])
            lab += f"  sched {q.group(1) if q else '?'}"
        out.append((a, b, lab))
    return out


def series(log, lag_s):
    m = log["meas"]
    m = m[m["accepted"] == 1]
    tx = log["link_tx"]
    if len(tx):   # only frames the STM32 was following (not auto-tune jog, hold, manual)
        k = np.clip(np.searchsorted(tx["t"], m["t_cap"]) - 1, 0, len(tx) - 1)
        m = m[(tx["mode"][k] == 1) | (tx["mode"][k] == 2)]
    # one measurement per frame (a frame can carry a detector and an NCC measurement with the same
    # capture time: two points at one instant make the rate estimate explode)
    m = m[np.argsort(m["t_cap"], kind="stable")]
    keep = np.append(np.diff(m["t_cap"]) > 1_000_000, True)      # last of each capture time
    m = m[keep]
    rx = log["link_rx"]
    if len(m) < 20 or len(rx) < 20:
        raise SystemExit("log needs accepted measurements and STATUS frames (run with the STM32 link)")
    psi, theta = los_from_pixel(m["u"].astype(float), m["v"].astype(float), log["config"])
    t_rx = rx["t"].astype(np.int64) - 2_000_000           # STATUS sampled ~2 ms before receipt
    gimbal = {}
    for ax in ("pan", "tilt"):
        goal = rx["pan_goal" if ax == "pan" else "tilt_goal"].astype(float)
        ang = (goal - 2048.0) * SIGN[ax] / CPR
        gimbal[ax] = (lambda tt, ang=ang: np.interp(tt - lag_s * 1e9, t_rx, ang))
    return m["t_cap"].astype(np.int64), {"pan": psi, "tilt": theta}, gimbal


def analyse(t, rel, gfun):
    ts = t * 1e-9
    ab = rel + gfun(t)
    abf = medfilt(ab, 5)
    v = np.gradient(abf, ts) if len(ts) > 2 else np.zeros_like(ts)
    v = np.convolve(v, np.ones(9) / 9, "same")
    mov = np.abs(v) > 10 * DEG
    r = {"stops": []}
    # steady part of the ramps: moving for 0.15 s on both sides
    sel = [i for i in np.where(mov)[0] if mov[np.abs(ts - ts[i]) < 0.15].all()]
    if len(sel) > 10:
        sel = np.array(sel)
        lg = rel[sel] * np.sign(v[sel])                       # + = gimbal behind the target
        r.update(speed=float(np.mean(np.abs(v[sel])) / DEG), lag_deg=float(np.mean(lg) / DEG),
                 lag_ms=float(np.mean(lg / np.abs(v[sel])) * 1e3), rms=float(np.sqrt(np.mean(rel[sel] ** 2)) / DEG))
    i = 1
    n = len(ts)
    while i < n:
        if mov[i - 1] and not mov[i]:
            j = i
            while j < n and not mov[j]:
                j += 1
            after = (ts > ts[i] + 0.3) & (ts < ts[i] + 0.6)
            win = np.where((ts >= ts[i] - 0.3) & (ts <= ts[i] + 0.8))[0]
            gap = np.max(np.diff(ts[win])) if len(win) > 2 else 1.0    # target measured all along
            if ts[min(j, n - 1)] - ts[i] > 0.6 and after.sum() >= 10 and gap < 0.1:
                d = np.sign(np.mean(v[max(0, i - 10):i]))
                target = float(np.median(ab[after]))
                tg = np.arange(t[i] - 200_000_000, t[i] + 1_500_000_000, 5_000_000)
                G = gfun(tg)
                err = np.abs(G - target)
                tw = (tg - t[i]) * 1e-9
                settle = next((tw[q] for q in range(len(tw)) if tw[-1] - tw[q] > 0.3 and
                               np.all(err[(tw >= tw[q]) & (tw <= tw[q] + 0.3)] < 0.5 * DEG)), None)
                r["stops"].append(dict(t=ts[i], over=max(0.0, float(np.max(d * (G - target)))) / DEG, settle=settle))
            i = j
        i += 1
    return r, ab, v


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("log")
    ap.add_argument("-o", "--out", default=None, help="PNG plot (one row per condition)")
    ap.add_argument("--lag-ms", type=float, default=45.0, help="goal -> image lag (Auto-tune 'servo lag')")
    ap.add_argument("--min-s", type=float, default=8.0, help="ignore conditions shorter than this")
    a = ap.parse_args()
    log = read_log(a.log)
    t, rel, gimbal = series(log, a.lag_ms * 1e-3)
    conds = conditions(log, int(t[0]), int(t[-1]) + 1, a.min_s)
    print(f"# {a.log}   ({len(conds)} conditions, servo lag {a.lag_ms:.0f} ms)")
    for n in log["notes"]:
        if n.startswith("autotune Auto-tune done") or n.startswith("autotune Auto-tune pan") or n.startswith("autotune Auto-tune tilt"):
            print("  " + n[9:])
    rows = []
    for c0, c1, lab in conds:
        w = (t >= c0) & (t < c1)
        print(f"\n=== {(c0 - t[0]) * 1e-9:5.0f}-{(c1 - t[0]) * 1e-9:.0f} s   {lab}")
        for ax in ("pan", "tilt"):
            if w.sum() < 20:
                continue
            r, ab, v = analyse(t[w], rel[ax][w], gimbal[ax])
            rows.append((c0, c1, lab, ax, t[w], ab, r))
            if "speed" not in r:
                continue                                       # this axis did not move
            line = f"  [{ax:4}] ramps {r['speed']:4.1f} deg/s: lag {r['lag_deg']:.2f} deg = {r['lag_ms']:.0f} ms (RMS {r['rms']:.2f})"
            if r["stops"]:
                ov = [s["over"] for s in r["stops"]]
                st = [s["settle"] for s in r["stops"] if s["settle"] is not None]
                line += (f" | stops {len(ov)}: overshoot {np.mean(ov):.2f} (max {np.max(ov):.2f}) deg, "
                         f"settle {np.mean(st) if st else float('nan'):.2f} s")
            print(line)
    if a.out:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
        moving = [x for x in rows if "speed" in x[6]]
        if moving:
            fig, axs = plt.subplots(len(moving), 1, figsize=(13, 2.8 * len(moving)), squeeze=False)
            for k, (c0, c1, lab, ax, tt, ab, r) in enumerate(moving):
                A = axs[k][0]
                tg = np.arange(c0, c1, 5_000_000)
                A.plot((tt - c0) * 1e-9, ab / DEG, ".", ms=2, label="target")
                A.plot((tg - c0) * 1e-9, gimbal[ax](tg) / DEG, "-", lw=1, label="gimbal")
                A.set_title(f"{ax}: {lab}", fontsize=9)
                A.set_ylabel("deg")
                A.legend(loc="upper right", fontsize=8)
                A.grid(alpha=0.3)
            axs[-1][0].set_xlabel("time in condition [s]")
            fig.tight_layout()
            fig.savefig(a.out, dpi=100)
            print(f"\nplot: {a.out}")


if __name__ == "__main__":
    sys.exit(main())
