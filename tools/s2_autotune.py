#!/usr/bin/env python3
"""
s2_autotune.py - Stage 2 leveller gain sweep over the ST-LINK VCP (firmware env los5).

The base stays still. Each test injects a reference tilt step into the running leveller
('s2 step r|p <deg> <ms>': 0 -> deg -> 0) and reads back the 250 Hz response the firmware recorded.
The sweep raises the gains one at a time and stops at the first unstable value:
    A) Ki  (kp = kd = 0)        speed of the integral loop; stops when it rings
    B) Kd  at the chosen Ki     gyro damping; rejected if the command starts to buzz
    C) Kp  at the chosen Ki,Kd  faster first reaction
    D) verify both axes, both signs, then 's2 gains' + 's2 save' (unless --no-save)

Safety: the firmware aborts a step (levelling off -> neutral) at 8 deg tracking error or a base beyond
20 deg; this script also stops on any fault / ESTOP / RAMP_OUT line and on Ctrl-C ('s2 level off').
Close the serial monitor first: the port can have one user only.

    pio run -e los5 -t autotune           (VS Code: PlatformIO > los5 > Custom > S2 autotune)
    python s2_autotune.py --port COM3
    python s2_autotune.py --sim            (offline test against a model of the mechanism)
"""
import argparse
import json
import math
import os
import sys
import time

AMP_DEG = 3.0                   # axis alignment step
SWEEP_AMP = 6.0                 # gain sweeps: large enough that link play does not hide the loop gain
VERIFY_AMPS = (3.0, -3.0, 7.0, -7.0)
HOLD_MS = 1200
DT = 0.004                      # firmware records every 2nd 500 Hz tick
SAFE = (0.0, 4.0, 0.0)          # gains used to (re)enter RUN

KI_LIST = [4, 6, 8, 12, 16, 24, 32]
KD_LIST = [0.0, 0.002, 0.004, 0.008, 0.012]
KP_LIST = [0.0, 0.1, 0.2, 0.4, 0.6]

# pass criteria on the normalised response r = (tilt - base) / amp
OVERSHOOT_MAX = 0.25
CROSSINGS_MAX = 2
STEADY_MAX = 0.15
COUPLING_MAX = 0.5              # off-axis motion / amp (a large value means rotated axes)
JITTER_FACTOR = 3.0             # command buzz vs the Kd = 0 reference


class Abort(Exception):
    pass


# ---------------------------------------------------------------------------------------------------
# link
# ---------------------------------------------------------------------------------------------------
class Link:
    def __init__(self, port, log):
        self.p = port
        self.buf = b""
        self.log = log

    def send(self, cmd):
        self.log.write(">> " + cmd + "\n")
        self.p.write((cmd + "\r\n").encode())

    def lines(self, timeout):
        """yield complete lines until timeout (seconds) passes"""
        t_end = time.time() + timeout
        while time.time() < t_end:
            chunk = self.p.read(4096)
            if chunk:
                self.buf += chunk
            while b"\n" in self.buf:
                ln, self.buf = self.buf.split(b"\n", 1)
                s = ln.decode(errors="replace").strip()
                if s:
                    self.log.write(s + "\n")
                    check_alarm(s)
                    yield s
            if not chunk:
                time.sleep(0.005)

    def wait(self, pred, timeout):
        for s in self.lines(timeout):
            if pred(s):
                return s
        return None

    def drain(self, t=0.3):
        for _ in self.lines(t):
            pass


ALARMS = ("ESTOP", "RAMP_OUT", "fault:", "PREVIOUS RUN")


def check_alarm(s):
    if s.startswith("[s2]") and any(a in s for a in ALARMS):
        raise Abort("firmware: " + s)


def stat(link):
    """returns (state, level, gains) from 's2 stat'"""
    link.send("s2 stat")
    state = level = None
    gains = None
    for s in link.lines(1.5):
        if s.startswith("S2 "):
            parts = s.split()
            state = parts[1]
            for p in parts:
                if p.startswith("level="):
                    level = p[6:]
        if s.startswith("gains kp"):
            t = s.split()
            gains = (float(t[2]), float(t[4]), float(t[6]))
        if s.startswith("bus frames"):
            break
    return state, level, gains


def set_gains(link, g):
    # a byte lost on the console line garbles the command ("? 'help'"): resend
    for _ in range(3):
        link.send("s2 gains %.4f %.3f %.5f" % g)
        r = link.wait(lambda s: s.startswith("gains") or s.startswith("?"), 1.5)
        if r == "gains set":
            return
        link.drain(0.2)
    raise Abort("gains not accepted: %r" % (g,))


def enter_run(link):
    """from OFF / NEUTRAL / RUN to RUN with the safe gains, settled"""
    state, _, _ = stat(link)
    if state is None:
        raise Abort("no answer to 's2 stat' (wrong port, or the monitor still has it?)")
    if state in ("ESTOP",):
        raise Abort("ESTOP latched: release / RESET first")
    if state == "OFF":
        link.send("s2 start")
        if not link.wait(lambda s: s.startswith("[s2] NEUTRAL"), 8.0):
            raise Abort("'s2 start' did not reach NEUTRAL")
    set_gains(link, SAFE)
    if state != "RUN":
        link.send("s2 level on")
        if not link.wait(lambda s: s.startswith("[s2] RUN"), 6.0):
            st, _, _ = stat(link)
            if st != "RUN":
                raise Abort("'s2 level on' did not reach RUN (mount/dir/IMU ok?)")
    link.drain(2.5)                   # settle at the safe gains


# ---------------------------------------------------------------------------------------------------
# one step test
# ---------------------------------------------------------------------------------------------------
def run_step(link, axis, amp, hold_ms, tries=3):
    res = run_step1(link, axis, amp, hold_ms)
    while res.get("status") in ("garbled", "timeout") and tries > 1:
        tries -= 1
        link.drain(0.5)
        res = run_step1(link, axis, amp, hold_ms)
    return res


def run_step1(link, axis, amp, hold_ms):
    link.send("s2 step %s %.2f %d" % (axis, amp, hold_ms))
    hdr = None
    rows = []
    t_end = time.time() + 15.0
    for s in link.lines(15.0):
        if s.startswith("STEP refused"):
            return {"status": "refused", "msg": s}
        if hdr is None and s.startswith("?"):
            return {"status": "garbled"}
        if s.startswith("STEP BEGIN"):
            hdr = dict(kv.split("=", 1) for kv in s.split()[2:])
        elif s.startswith("D,") and hdr is not None:
            v = s[2:].split(",")
            if len(v) == 4:
                rows.append([int(x) / 100.0 for x in v])
        elif s == "STEP END":
            break
        if time.time() > t_end:
            break
    if hdr is None:
        return {"status": "timeout"}
    return {"status": hdr["status"], "pre": int(hdr["pre"]), "hold": int(hdr["hold"]),
            "axis": axis, "amp": amp, "rows": rows}


def crossings(err, hyst=0.05):
    n, side = 0, 0
    for e in err:
        s = 1 if e > hyst else (-1 if e < -hyst else 0)
        if s and side and s != side:
            n += 1
        if s:
            side = s
    return n


def segment_metrics(y, start, end, y_from, y_to, u):
    """response of y over [start, end) to a reference jump y_from -> y_to"""
    a = y_to - y_from
    r = [(y[i] - y_from) / a for i in range(start, min(end, len(y)))]
    if len(r) < 20:
        return None
    m = {}
    m["overshoot"] = max(0.0, max(r) - 1.0)
    i10 = next((i for i, v in enumerate(r) if v >= 0.1), None)
    i90 = next((i for i, v in enumerate(r) if v >= 0.9), None)
    m["rise_s"] = (i90 - i10) * DT if (i10 is not None and i90 is not None) else None
    out = [i for i, v in enumerate(r) if abs(v - 1.0) > 0.1]
    m["settle_s"] = (out[-1] + 1) * DT if out else 0.0
    m["settled"] = bool(not out or out[-1] < len(r) - 25)          # inside the band for the last 0.1 s
    first90 = i90 if i90 is not None else len(r)
    m["crossings"] = crossings([v - 1.0 for v in r[first90:]])
    tail = r[int(len(r) * 0.75):]
    m["steady"] = sum(abs(v - 1.0) for v in tail) / len(tail)
    ut = u[start + int((end - start) * 0.6):end]
    du = [ut[i + 1] - ut[i] for i in range(len(ut) - 1)]
    m["jitter"] = math.sqrt(sum(d * d for d in du) / len(du)) if du else 0.0
    return m


def analyse(res):
    if res.get("status") != "ok":
        return {"pass": False, "why": "firmware " + res.get("status", "?")}
    ax = 0 if res["axis"] == "r" else 1
    rows = res["rows"]
    y = [row[ax] for row in rows]
    o = [row[1 - ax] for row in rows]
    u = [row[2 + ax] for row in rows]
    pre, hold, amp = res["pre"], res["hold"], res["amp"]
    base = sum(y[:pre]) / pre
    obase = sum(o[:pre]) / pre
    up = segment_metrics(y, pre, pre + hold, base, base + amp, u)
    dn = segment_metrics(y, pre + hold, pre + 2 * hold, base + amp, base, u)
    if up is None or dn is None:
        return {"pass": False, "why": "short record"}
    m = {k: max(up[k], dn[k]) for k in ("overshoot", "settle_s", "crossings", "steady", "jitter")}
    rises = [x for x in (up["rise_s"], dn["rise_s"]) if x is not None]
    m["rise_s"] = max(rises) if rises else None
    m["settled"] = up["settled"] and dn["settled"]
    m["coupling"] = max(abs(v - obase) for v in o) / abs(amp)
    # direction of the first motion (0.04..0.30 s) vs the commanded one: a fixed angle = frame misalignment
    r0 = sum(row[0] for row in rows[:pre]) / pre
    p0 = sum(row[1] for row in rows[:pre]) / pre
    dr = sum(rows[i][0] - r0 for i in range(pre + 10, pre + 75))
    dp = sum(rows[i][1] - p0 for i in range(pre + 10, pre + 75))
    want = 0.0 if ax == 0 else 90.0
    if amp < 0:
        want += 180.0
    m["dir_err"] = (math.degrees(math.atan2(dp, dr)) - want + 180.0) % 360.0 - 180.0
    why = []                          # instability: stops a sweep
    if m["overshoot"] > OVERSHOOT_MAX: why.append("overshoot %.0f%%" % (100 * m["overshoot"]))
    if m["crossings"] > CROSSINGS_MAX: why.append("rings (%d crossings)" % m["crossings"])
    if m["coupling"] > COUPLING_MAX: why.append("off-axis %.0f%%" % (100 * m["coupling"]))
    m["pass"] = not why               # stable (a slow response still passes)
    m["slow"] = (not m["settled"]) or m["steady"] > STEADY_MAX
    m["why"] = ", ".join(why)
    m["score"] = m["settle_s"] + 2.0 * m["overshoot"] + 5.0 * m["steady"] + 0.1 * m["crossings"]
    return m


# ---------------------------------------------------------------------------------------------------
# sweep
# ---------------------------------------------------------------------------------------------------
class Tuner:
    def __init__(self, link, outdir, say):
        self.link = link
        self.out = outdir
        self.say = say
        self.n = 0
        self.history = []

    def measure(self, g, axes=("r", "p"), amps=(SWEEP_AMP,)):
        set_gains(self.link, g)
        self.link.drain(1.5)
        worst = None
        for axis in axes:
            for amp in amps:
                res = run_step(self.link, axis, amp, HOLD_MS)
                if res.get("status") == "refused":
                    enter_run(self.link)
                    set_gains(self.link, g)
                    self.link.drain(1.5)
                    res = run_step(self.link, axis, amp, HOLD_MS)
                m = analyse(res)
                self.n += 1
                self.save_csv(res, g, axis, amp, m)
                self.history.append({"gains": g, "axis": axis, "amp": amp,
                                     **{k: v for k, v in m.items() if k != "rows"}})
                self.say("  kp %.3f ki %5.1f kd %.4f  %s%+.0f  %s" % (g[0], g[1], g[2], axis, amp, fmt(m)))
                if res.get("status") == "abort":
                    self.say("    -> aborted by the firmware (diverging); back to the safe gains")
                    enter_run(self.link)
                if worst is None or (not m["pass"] and worst["pass"]) or \
                        (m["pass"] == worst["pass"] and m.get("score", 99) > worst.get("score", 99)):
                    worst = m
                if not m["pass"]:
                    return worst            # no need to test the other axis
                self.link.drain(0.8)
        return worst

    def save_csv(self, res, g, axis, amp, m):
        if "rows" not in res:
            return
        fn = os.path.join(self.out, "step%02d_kp%.3f_ki%.1f_kd%.4f_%s%+.0f.csv" % (self.n, g[0], g[1], g[2], axis, amp))
        with open(fn, "w") as f:
            f.write("t_s,ref_deg,tilt_r,tilt_p,u_r,u_p\n")
            pre, hold = res["pre"], res["hold"]
            for i, row in enumerate(res["rows"]):
                ref = amp if pre <= i < pre + hold else 0.0
                f.write("%.3f,%.2f,%.2f,%.2f,%.2f,%.2f\n" % (i * DT, ref, *row))

    def direction(self):
        """mean direction error of a roll and a pitch step at the safe gains"""
        set_gains(self.link, SAFE)
        self.link.drain(1.5)
        d = []
        for axis in ("r", "p"):
            res = run_step(self.link, axis, AMP_DEG, HOLD_MS)
            m = analyse(res)
            self.n += 1
            self.save_csv(res, SAFE, axis, AMP_DEG, m)
            if "dir_err" not in m:
                raise Abort("alignment step failed (%s)" % m.get("why"))
            self.say("  align %s+3  dir %+5.1f deg  off-axis %3.0f%%" % (axis, m["dir_err"], 100 * m["coupling"]))
            d.append(m["dir_err"])
            self.link.drain(0.8)
        return sum(d) / len(d)

    def align(self):
        say = self.say
        say("0) axis alignment (Ki %.0f)" % SAFE[1])
        phi = self.direction()
        total = 0.0
        for _ in range(3):
            if abs(phi) < 4.0:
                break
            self.link.send("s2 cal yaw %.1f" % phi)
            if not self.link.wait(lambda s: s.startswith("mount yaw trimmed"), 1.5):
                raise Abort("'s2 cal yaw' not accepted (old firmware?)")
            total += phi
            self.link.drain(1.5)
            new = self.direction()
            if abs(new) > abs(phi):              # wrong way round: undo twice
                self.link.send("s2 cal yaw %.1f" % (-2.0 * phi))
                self.link.wait(lambda s: s.startswith("mount yaw trimmed"), 1.5)
                total -= 2.0 * phi
                self.link.drain(1.5)
                new = self.direction()
            phi = new
        say("   -> mount yaw trim %+.1f deg in total, residual %+.1f deg" % (total, phi))
        self.yaw_trim = total
        return total

    def run(self):
        say = self.say
        self.align()
        say("A) Ki sweep (kp = kd = 0)")
        ki_ok, ki_fail = None, None
        for ki in KI_LIST:
            m = self.measure((0.0, float(ki), 0.0))
            if m["pass"]:
                ki_ok = float(ki)
            else:
                ki_fail = float(ki)
                break
        if ki_ok is None:
            raise Abort("even Ki %.0f is not stable (%s): check the CSV - not a gain problem" % (KI_LIST[0], m["why"]))
        ki = ki_ok if ki_fail is None else max(float(KI_LIST[0]), min(ki_ok, 0.7 * ki_fail))
        ki = round(ki, 1)
        say("   -> Ki %.1f (last stable %.1f%s)" % (ki, ki_ok, ", rings at %.0f" % ki_fail if ki_fail else ""))

        say("B) Kd sweep at Ki %.1f" % ki)
        best, j0 = None, None
        for kd in KD_LIST:
            m = self.measure((0.0, ki, kd))
            if j0 is None:
                j0 = max(m.get("jitter", 0.0), 0.01)
            if not m["pass"]:
                break
            if m["jitter"] > JITTER_FACTOR * j0 and kd > 0:
                say("    -> command buzz (jitter x%.1f), stop" % (m["jitter"] / j0))
                break
            if best is None or m["score"] < best[1]:
                best = (kd, m["score"])
        kd = best[0] if best else 0.0
        say("   -> Kd %.4f" % kd)

        say("C) Kp sweep at Ki %.1f Kd %.4f" % (ki, kd))
        best = None
        for kp in KP_LIST:
            m = self.measure((kp, ki, kd))
            if not m["pass"]:
                break
            if m["jitter"] > JITTER_FACTOR * j0 and kp > 0:
                say("    -> command buzz (jitter x%.1f), stop" % (m["jitter"] / j0))
                break
            if best is None or m["score"] < best[1] - 0.02:
                best = (kp, m["score"])
        kp = best[0] if best else 0.0
        say("   -> Kp %.3f" % kp)

        g = (kp, ki, kd)
        say("D) verify kp %.3f ki %.1f kd %.4f, both axes, +-3 and +-7 deg" % g)
        m = self.measure(g, axes=("r", "p"), amps=VERIFY_AMPS)
        if m["pass"] and m["slow"]:
            m["pass"] = False
            m["why"] = "stable but does not settle within %.1f s" % (HOLD_MS / 1000.0)
        return g, m


def fmt(m):
    if "overshoot" not in m:
        return "FAIL: " + m.get("why", "")
    s = "dir %+5.1f  os %3.0f%%  settle %.2fs  rings %d  ss %3.0f%%  off-axis %3.0f%%  jit %.3f" % (
        m.get("dir_err", 0.0), 100 * m["overshoot"], m["settle_s"], m["crossings"], 100 * m["steady"], 100 * m["coupling"], m["jitter"])
    return s + (("  ok (slow)" if m["slow"] else "  ok") if m["pass"] else "  UNSTABLE: " + m["why"])


# ---------------------------------------------------------------------------------------------------
# offline model (--sim): servo lag + IMU delay + the firmware's controller, for testing this script
# ---------------------------------------------------------------------------------------------------
class SimPort:
    """Speaks just enough of the console protocol. Plant per axis: platform tilt follows the commanded
    tilt through a 35 ms first-order servo lag plus a 30 ms IMU/bus delay; gyro = d(tilt)/dt."""

    def __init__(self, tau=0.035, delay=0.030, rotate_deg=0.0):
        self.out = b""
        self.state = "OFF"
        self.level = False
        self.g = [0.76, 32.0, 0.008]
        self.tau, self.nd = tau, int(round(delay / 0.002))
        self.rot = math.radians(rotate_deg)
        self.reset_plant()

    def reset_plant(self):
        self.x = [0.0, 0.0]
        self.u = [0.0, 0.0]
        self.e_prev = [0.0, 0.0]
        self.w_prev = [0.0, 0.0]
        self.hist = [[0.0, 0.0]] * (self.nd + 2)

    def emit(self, s):
        self.out += (s + "\r\n").encode()

    def write(self, b):
        for line in b.decode().split("\r\n"):
            if line:
                self.cmd(line.split())

    def read(self, n):
        o, self.out = self.out[:n], self.out[n:]
        return o

    def tick(self, sp):
        meas = self.hist[0]
        w = [(self.hist[1][i] - self.hist[0][i]) / -0.002 for i in range(2)]
        kp, ki, kd = self.g
        rate = math.radians(120) * 0.002
        for i in range(2):
            e = -(meas[i] - sp[i])
            if abs(e) < math.radians(0.1):
                e = 0.0
            cand = self.u[i] + kp * (e - self.e_prev[i]) + ki * e * 0.002 - kd * (w[i] - self.w_prev[i])
            du = max(-rate, min(rate, cand - self.u[i]))
            self.u[i] += du
            self.e_prev[i], self.w_prev[i] = e, w[i]
        c, s = math.cos(self.rot), math.sin(self.rot)
        cmd = [c * self.u[0] - s * self.u[1], s * self.u[0] + c * self.u[1]]
        for i in range(2):
            self.x[i] += (cmd[i] - self.x[i]) * 0.002 / self.tau
        self.hist = self.hist[1:] + [[self.x[0], self.x[1]]]
        return meas

    def cmd(self, t):
        if t[:2] == ["s2", "stat"]:
            self.emit("S2 %s fault=none level=%s mount=cal dir=1,1,1" % (self.state, "on" if self.level else "off"))
            self.emit("gains kp %.3f ki %.2f kd %.4f" % tuple(self.g))
            self.emit("bus frames 1 busy_skip 0 reads 1 ok 1 fail 0")
        elif t[:2] == ["s2", "start"]:
            self.state = "NEUTRAL"
            self.emit("[s2] NEUTRAL")
        elif t[:2] == ["s2", "gains"]:
            self.g = [float(x) for x in t[2:5]]
            self.emit("gains set")
        elif t[:3] == ["s2", "level", "on"]:
            self.level = True
            self.state = "RUN"
            self.reset_plant()
            self.emit("[s2] RUN")
        elif t[:3] == ["s2", "level", "off"]:
            self.level = False
            self.state = "NEUTRAL"
            self.emit("[s2] NEUTRAL")
        elif t[:3] == ["s2", "cal", "yaw"]:
            self.rot -= math.radians(float(t[3]))
            self.emit("mount yaw trimmed by %s deg" % t[3])
        elif t[:2] == ["s2", "save"]:
            self.emit("saved")
        elif t[:2] == ["s2", "step"]:
            if self.state != "RUN":
                self.emit("STEP refused: not in RUN")
                return
            ax = 0 if t[2] == "r" else 1
            amp = math.radians(float(t[3]))
            hold = int(float(t[4]) / 4)
            pre = 50
            sp = [0.0, 0.0]
            rows, status = [], "ok"
            for k in range(2 * (pre + 2 * hold)):
                meas = self.tick(sp)
                if k % 2 == 0:
                    i = k // 2
                    rows.append([round(math.degrees(v) * 100) for v in (meas[0], meas[1], self.u[0], self.u[1])])
                    if abs(meas[ax] - sp[ax]) > math.radians(12):
                        status = "abort"
                        self.level = False
                        self.state = "NEUTRAL"
                        break
                    j = i + 1
                    sp = [0.0, 0.0]
                    if pre <= j < pre + hold:
                        sp[ax] = amp
            self.emit("STEP BEGIN axis=%s amp_cdeg=%d pre=%d hold=%d n=%d status=%s kp=0 ki=0 kd=0"
                      % (t[2], round(math.degrees(amp) * 100), pre, hold, len(rows), status))
            for r in rows:
                self.emit("D,%d,%d,%d,%d" % tuple(r))
            self.emit("STEP END")
            if status == "abort":
                self.emit("[s2] NEUTRAL")


# ---------------------------------------------------------------------------------------------------
def find_port():
    from serial.tools import list_ports
    for p in list_ports.comports():
        d = (p.description or "") + " " + (p.hwid or "")
        if p.vid == 0x0483 or "STLink" in d or "STM" in d:
            return p.device
    return None


def record(link, secs, outdir, say):
    """RUN with the stored gains, 100 Hz 's2 log fast' for secs seconds -> record.csv + a per-second summary"""
    rows = []
    try:
        link.send("")
        link.drain(0.5)
        state, level, g = stat(link)
        say("state %s level %s gains %s" % (state, level, g))
        if state == "OFF":
            link.send("s2 start")
            link.wait(lambda s: s.startswith("[s2] NEUTRAL"), 8.0)
        if state != "RUN":
            link.send("s2 level on")
            if not link.wait(lambda s: s.startswith("[s2] RUN"), 6.0):
                raise Abort("did not reach RUN")
        link.drain(1.0)
        say(">>> RECORDING %.0f s: shake the base hard for ~3 s, then hold it still <<<" % secs)
        # a byte lost on the console line garbles the command ("? 'help'"): resend until data flows
        for _ in range(3):
            link.send("s2 log fast")
            first = link.wait(lambda s: s[:1].isdigit() or s.startswith("?"), 1.0)
            if first and first[:1].isdigit():
                break
        else:
            raise Abort("'s2 log fast' not accepted (console line noise)")
        t_end = time.time() + secs
        last_say = 0
        for s in link.lines(secs):
            v = s.split(",")
            if len(v) == 10 and v[0].isdigit():
                try:
                    rows.append([int(v[0])] + [float(x) for x in v[1:5]] + [int(x) for x in v[5:10]])
                except ValueError:
                    pass
            left = int(t_end - time.time())
            if left != last_say and left % 5 == 0:
                last_say = left
                say("  %2d s left" % left)
    except Abort as e:
        say("STOPPED: %s" % e)
    finally:
        link.send("s2 log off")
        link.drain(0.3)
        link.send("s2 level off")
        link.drain(0.3)
    fn = os.path.join(outdir, "record.csv")
    with open(fn, "w") as f:
        f.write("ms,roll,pitch,u_r,u_p,s3,s4,s5,imu_age,flags\n")
        for r in rows:
            f.write(",".join(str(x) for x in r) + "\n")
    say("%d samples -> %s" % (len(rows), fn))
    if rows:
        t0 = rows[0][0]
        say(" sec | tilt rms deg | tilt max | u max | flags")
        sec = 0
        while True:
            w = [r for r in rows if sec * 1000 <= r[0] - t0 < (sec + 1) * 1000]
            if not w:
                break
            tr = math.sqrt(sum(r[1] ** 2 + r[2] ** 2 for r in w) / len(w))
            tm = max(math.hypot(r[1], r[2]) for r in w)
            um = max(math.hypot(r[3], r[4]) for r in w)
            fl = 0
            for r in w:
                fl |= r[9]
            say(" %3d | %6.2f | %6.2f | %6.2f | %d" % (sec, tr, tm, um, fl))
            sec += 1
    say("levelling left OFF. 's2 level on' to run again.")
    return 0


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--port")
    ap.add_argument("--out", default=os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "docs", "field_runs", "stage2_tune"))
    ap.add_argument("--no-save", action="store_true", help="do not 's2 save' the result")
    ap.add_argument("--check", action="store_true", help="only measure the current gains (no sweep)")
    ap.add_argument("--record", type=float, default=0.0, help="record N s of 100 Hz telemetry in RUN (current gains)")
    ap.add_argument("--sim", action="store_true")
    ap.add_argument("--sim-rotate", type=float, default=0.0, help="sim: axis error in deg")
    a = ap.parse_args()

    stamp = time.strftime("%Y%m%d_%H%M%S")
    outdir = os.path.abspath(os.path.join(a.out, ("sim_" if a.sim else "") + stamp))
    os.makedirs(outdir, exist_ok=True)
    logf = open(os.path.join(outdir, "console.log"), "w")
    summary = open(os.path.join(outdir, "summary.txt"), "w")

    def say(s):
        print(s, flush=True)
        summary.write(s + "\n")
        summary.flush()

    if a.sim:
        port = SimPort(rotate_deg=a.sim_rotate)
    else:
        import serial
        name = a.port or find_port()
        if not name:
            say("no ST-LINK VCP found; pass --port COMx")
            return 2
        try:
            port = serial.Serial(name, 115200, timeout=0.02)
        except Exception as e:  # noqa: BLE001
            say("cannot open %s: %s\n-> close the PlatformIO serial monitor (it holds the port) and run again" % (name, e))
            return 2
        say("port " + name)
        time.sleep(0.2)
        port.reset_input_buffer()

    link = Link(port, logf)
    say("log folder " + outdir)
    if a.record > 0:
        return record(link, a.record, outdir, say)
    say("BASE MUST STAY STILL. Hand near B1 (ESTOP). Ctrl-C stops.")
    rc = 0
    result = None
    try:
        link.send("")
        link.drain(0.5)
        _, _, g0 = stat(link)
        say("gains before: %s" % (g0,))
        enter_run(link)
        tuner = Tuner(link, outdir, say)
        if a.check:
            g = g0 or SAFE
            m = tuner.measure(g, amps=VERIFY_AMPS)
        else:
            g, m = tuner.run()
        result = {"gains": g, "verify": {k: v for k, v in m.items()}}
        if m["pass"]:
            say("RESULT ok: s2 gains %.3f %.1f %.4f" % g)
            set_gains(link, g)
            if not a.no_save and not a.check:
                link.send("s2 level off")
                link.wait(lambda s: s.startswith("[s2] NEUTRAL"), 6.0)
                link.drain(0.5)
                link.send("s2 save")
                ok = link.wait(lambda s: s.startswith("saved") or s.startswith("FAILED"), 8.0)
                say("flash: %s" % ok)
        else:
            say("RESULT not verified (%s): safe gains %s left in RAM, nothing saved" % (m["why"], SAFE))
            set_gains(link, SAFE)
            rc = 1
        json.dump({"result": result, "history": tuner.history}, open(os.path.join(outdir, "summary.json"), "w"), indent=1)
    except Abort as e:
        say("STOPPED: %s" % e)
        try:
            set_gains(link, SAFE)
        except Exception:  # noqa: BLE001
            pass
        rc = 1
    except KeyboardInterrupt:
        say("STOPPED by Ctrl-C")
        rc = 1
    finally:
        try:
            link.send("s2 level off")
            link.drain(0.3)
        except Exception:  # noqa: BLE001
            pass
        say("levelling left OFF (neutral). 's2 level on' to run with the gains above.")
        logf.close()
    return rc


if __name__ == "__main__":
    sys.exit(main())
