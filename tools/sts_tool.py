#!/usr/bin/env python3
"""
sts_tool.py — Feetech STS3215 bus check without the vendor FD program (FE-URT-1 USB).

Finds which servo IDs answer, reads their position / voltage / temperature, and changes an ID
(written to EEPROM, survives power-off). Same protocol as stm32_controller/src/feetech_sts.c.

Wiring for this tool: FE-URT-1 USB -> PC (or Pi). Pull the STM32 D8 wire off the URT-1 first:
two masters on one bus garble each other. Servo power on.

  python sts_tool.py ports                     list serial ports
  python sts_tool.py scan  --port COM5         IDs 0..253 that answer (+ position, V, degC)
  python sts_tool.py setid --port COM5 1 2     ID 1 -> 2 (connect ONLY that servo)
  python sts_tool.py read  --port COM5 2       position / voltage / temperature of ID 2
  python sts_tool.py info  --port COM5 1       mode, angle limits, offset, torque, position of ID 1
  python sts_tool.py torque --port COM5 1 off  torque off (limp: turn it by hand) / on
  python sts_tool.py nudge --port COM5 1 100   turn ID 1 by +100 steps (8.8 deg) slowly, then hold.
                                               Sign -> direction: try a small step first and look.
  python sts_tool.py center --port COM5 1      present position becomes 2048 (= the front), kept
                                               after power-off. Torque goes off first.

Servo internal position loop (EEPROM 21 P, 22 D, 23 I; RAM 41 acceleration) — tuning 2026-12-08:
  python sts_tool.py regs   --port COM5 2 1            P/D/I, startup force, dead zone, acc, speed
  python sts_tool.py backup --port COM5 2 1            all EEPROM 0..39 + RAM 40..48 -> sts_backup_<time>.json
  python sts_tool.py setpid --port COM5 2 40 32        ID 2: P 40, D 32 (I unchanged) -> EEPROM, verified
  python sts_tool.py step   --port COM5 2 1            servo-only step response (+-4.4 deg x5): dead/t50/t90
  python sts_tool.py pwmtest --port COM5 2 --pwm 250   PWM-mode start delay (Pan only; mode 0 always restored)
  python sts_tool.py setacc --port COM5 2 0            RAM acceleration (lost at power-off)
  python sts_tool.py restore --port COM5 sts_backup_<time>.json    P/D/I/startup/dead zone back
  EEPROM writes need torque OFF: the servo goes limp for a moment -> hold the tilt head by hand.

Linux / Pi: --port /dev/ttyUSB0 (or /dev/ttyACM0). Needs pyserial: pip install pyserial
Project IDs: Tilt 1, Pan 2, Stage 2 legs 3, 4, 5.
"""
import argparse
import sys
import time

BAUD = 1_000_000
INST_PING, INST_READ, INST_WRITE = 0x01, 0x02, 0x03
ADDR_ID, ADDR_LOCK = 5, 55            # EEPROM: ID; 55 = write lock (0 unlocked, 1 locked)
ADDR_POS, ADDR_VOLT, ADDR_TEMP = 56, 62, 63
ADDR_MIN_ANG, ADDR_MAX_ANG, ADDR_OFFSET, ADDR_MODE, ADDR_TORQUE = 9, 11, 31, 33, 40
ADDR_ACC, ADDR_GOAL, ADDR_SPEED = 41, 42, 46
MODES = {0: "position (servo)", 1: "constant speed (WHEEL: spins on a speed command)", 2: "PWM", 3: "step"}


def checksum(body):
    return (~sum(body)) & 0xFF


def packet(sid, inst, params=b""):
    body = bytes([sid, len(params) + 2, inst]) + bytes(params)
    return b"\xff\xff" + body + bytes([checksum(body)])


def parse_reply(buf, sid):
    """(error, params) of the first valid status packet from `sid` in buf, else None.
    The caller strips an echo of its own request first (half-duplex adapters may echo it)."""
    i = buf.find(b"\xff\xff")
    while 0 <= i and i + 4 <= len(buf):
        rid, ln = buf[i + 2], buf[i + 3]
        end = i + 4 + ln
        if ln >= 2 and end <= len(buf) and rid == sid and checksum(buf[i + 2:end - 1]) == buf[end - 1]:
            return buf[i + 4], bytes(buf[i + 5:end - 1])
        i = buf.find(b"\xff\xff", i + 1)
    return None


class Bus:
    def __init__(self, port):
        import serial  # pyserial
        self.s = serial.Serial(port, BAUD, timeout=0)

    def xfer(self, sid, inst, params=b"", wait=0.006):
        self.s.reset_input_buffer()
        req = packet(sid, inst, params)
        self.s.write(req)
        self.s.flush()
        t_end = time.time() + wait
        buf = b""
        while time.time() < t_end:
            buf += self.s.read(256)
            if len(buf) < len(req) and req.startswith(buf):
                continue                                  # (part of) our own echo so far
            r = parse_reply(buf[len(req):] if buf.startswith(req) else buf, sid)
            if r is not None:
                return r
        return None

    def ping(self, sid):
        return self.xfer(sid, INST_PING) is not None

    def read(self, sid, addr, n):
        r = self.xfer(sid, INST_READ, bytes([addr, n]))
        return None if r is None or len(r[1]) != n else r[1]

    def write(self, sid, addr, data):
        r = self.xfer(sid, INST_WRITE, bytes([addr]) + bytes(data), wait=0.02)
        return r is not None


def status(bus, sid):
    p = bus.read(sid, ADDR_POS, 2)
    v = bus.read(sid, ADDR_VOLT, 2)
    pos = (p[0] | p[1] << 8) & 0x7FFF if p else None
    return pos, (v[0] / 10.0 if v else None), (v[1] if v else None)


def fmt(sid, st):
    pos, volt, temp = st
    return (f"  ID {sid:3d}: pos {pos if pos is not None else '?':>4}"
            f"  {volt if volt is not None else '?'} V  {temp if temp is not None else '?'} degC")


def cmd_ports(_):
    from serial.tools import list_ports
    for p in list_ports.comports():
        print(f"  {p.device:12s} {p.description}")


def cmd_scan(a):
    bus = Bus(a.port)
    found = []
    for sid in range(0, 254):
        if bus.ping(sid):
            found.append(sid)
            print(fmt(sid, status(bus, sid)))
    if not found:
        print("no servo answered: servo power? STM32 D8 wire pulled off the URT-1? right port?")
    else:
        print(f"answered: {found}   (project: Tilt 1, Pan 2, legs 3 4 5)")


def cmd_read(a):
    bus = Bus(a.port)
    if not bus.ping(a.id):
        sys.exit(f"ID {a.id} does not answer")
    print(fmt(a.id, status(bus, a.id)))


def u16(b):
    return None if b is None else (b[0] | b[1] << 8)


def s15(v):
    """Feetech sign-magnitude: bit 11 (offset) is the sign."""
    return None if v is None else (-(v & 0x7FF) if v & 0x800 else v & 0x7FF)


def cmd_info(a):
    bus = Bus(a.port)
    if not bus.ping(a.id):
        sys.exit(f"ID {a.id} does not answer")
    mode = bus.read(a.id, ADDR_MODE, 1)
    lo, hi = u16(bus.read(a.id, ADDR_MIN_ANG, 2)), u16(bus.read(a.id, ADDR_MAX_ANG, 2))
    off = s15(u16(bus.read(a.id, ADDR_OFFSET, 2)))
    tq = bus.read(a.id, ADDR_TORQUE, 1)
    m = mode[0] if mode else None
    print(fmt(a.id, status(bus, a.id)))
    print(f"  mode      {m}  = {MODES.get(m, '?')}")
    print(f"  angle lim {lo} .. {hi}   (0 .. 0 = wheel mode, 0 .. 4095 = full turn)")
    print(f"  offset    {off}   (set by 'center' / web Set home)")
    print(f"  torque    {tq[0] if tq else '?'}   (0 limp, 1 holding)")
    if m == 1 or (lo == 0 and hi == 0):
        print("  WARNING: wheel mode -> a position command makes it spin. Firmware sets mode 0 at boot only if")
        print("           the servo is powered BEFORE the STM32 starts.")


def cmd_torque(a):
    bus = Bus(a.port)
    if not bus.ping(a.id):
        sys.exit(f"ID {a.id} does not answer")
    bus.write(a.id, ADDR_TORQUE, [1 if a.state == "on" else 0])
    print(f"ID {a.id} torque {a.state}")


def cmd_nudge(a):
    """Relative move inside the single-turn range [0, 4095]: never crosses the 0/4095 seam, so the
    direction is fixed by the sign (the servo would otherwise take the other way round)."""
    bus = Bus(a.port)
    if not bus.ping(a.id):
        sys.exit(f"ID {a.id} does not answer")
    p0 = status(bus, a.id)[0]
    if p0 is None:
        sys.exit("position read failed")
    if abs(a.delta) > 1024:
        sys.exit("one nudge is at most 1024 steps (90 deg): repeat it")
    goal = p0 + a.delta
    if not 0 <= goal <= 4095:
        sys.exit(f"{p0} {a.delta:+d} = {goal} leaves 0..4095 (the seam): turn by hand, or 'center' first")
    spd = max(50, min(a.speed, 1000))
    bus.write(a.id, ADDR_GOAL, [p0 & 0xFF, p0 >> 8, 0, 0, spd & 0xFF, spd >> 8]); time.sleep(0.02)  # hold here first
    bus.write(a.id, ADDR_ACC, [20]); time.sleep(0.01)
    bus.write(a.id, ADDR_TORQUE, [1]); time.sleep(0.05)
    bus.write(a.id, ADDR_GOAL, [goal & 0xFF, goal >> 8, 0, 0, spd & 0xFF, spd >> 8])
    t_end = time.time() + abs(a.delta) / spd + 1.5
    p = p0
    while time.time() < t_end:
        time.sleep(0.1)
        q = status(bus, a.id)[0]
        p = q if q is not None else p
        if abs(p - goal) <= 3:
            break
    print(f"ID {a.id}: {p0} -> {p} (goal {goal}), torque ON (holding). 'torque ... off' to release")


def cmd_center(a):
    bus = Bus(a.port)
    if not bus.ping(a.id):
        sys.exit(f"ID {a.id} does not answer")
    before = status(bus, a.id)[0]
    bus.write(a.id, ADDR_TORQUE, [0]); time.sleep(0.02)
    bus.write(a.id, ADDR_TORQUE, [128]); time.sleep(0.1)     # Feetech mid-position calibration
    after = status(bus, a.id)[0]
    print(f"ID {a.id}: position {before} -> {after} (expect ~2048), torque off")
    if after is None or abs(after - 2048) > 8:
        sys.exit("not confirmed: run info")


def cmd_setid(a):
    if not (0 <= a.new <= 253) or a.old == a.new:
        sys.exit("new ID must be 0..253 and differ from the old one")
    bus = Bus(a.port)
    if not bus.ping(a.old):
        sys.exit(f"ID {a.old} does not answer (run scan)")
    if bus.ping(a.new):
        sys.exit(f"ID {a.new} is already on the bus: connect ONLY the servo to change")
    bus.write(a.old, ADDR_LOCK, [0]); time.sleep(0.02)       # EEPROM unlock
    bus.write(a.old, ADDR_ID, [a.new]); time.sleep(0.05)      # new ID (the reply comes from new ID)
    bus.write(a.new, ADDR_LOCK, [1]); time.sleep(0.02)       # lock again under the new ID
    if bus.ping(a.new) and not bus.ping(a.old):
        print(f"ID {a.old} -> {a.new} done (kept after power-off)")
        print(fmt(a.new, status(bus, a.new)))
    else:
        sys.exit("ID change not confirmed: run scan")


TUNE_REGS = [(21, 1, "P"), (22, 1, "D"), (23, 1, "I"), (24, 2, "startup force"), (26, 1, "CW dead zone"),
             (27, 1, "CCW dead zone")]


def _need(bus, sid):
    if not bus.ping(sid):
        sys.exit(f"ID {sid} does not answer (STM32 D8 wire pulled off the URT-1? servo power?)")


def _rd(bus, sid, addr, n):
    for _ in range(3):
        b = bus.read(sid, addr, n)
        if b is not None:
            return b[0] if n == 1 else b[0] | b[1] << 8
        time.sleep(0.01)
    return None


def cmd_regs(a):
    bus = Bus(a.port)
    for sid in a.ids:
        _need(bus, sid)
        vals = {name: _rd(bus, sid, ad, n) for ad, n, name in TUNE_REGS}
        acc, spd, tq = _rd(bus, sid, ADDR_ACC, 1), _rd(bus, sid, ADDR_SPEED, 2), _rd(bus, sid, ADDR_TORQUE, 1)
        print(f"  ID {sid}: " + "  ".join(f"{k} {v}" for k, v in vals.items()) +
              f"  | acc {acc}  goal speed {spd}  torque {tq}")


def cmd_backup(a):
    import json
    bus = Bus(a.port)
    out = {"time": time.strftime("%Y-%m-%d %H:%M:%S"), "servos": {}}
    for sid in a.ids:
        _need(bus, sid)
        ee = bus.read(sid, 0, 40)
        ram = bus.read(sid, 40, 9)
        if ee is None or ram is None:
            sys.exit(f"ID {sid}: block read failed, nothing written - retry")
        out["servos"][str(sid)] = {"eeprom_0_39": list(ee), "ram_40_48": list(ram),
                                   "tune": {name: (ee[ad] if n == 1 else ee[ad] | ee[ad + 1] << 8)
                                            for ad, n, name in TUNE_REGS}}
        print(f"  ID {sid}: " + "  ".join(f"{k} {v}" for k, v in out["servos"][str(sid)]["tune"].items()) +
              f"  | acc {ram[1]}")
    fn = a.out or time.strftime("sts_backup_%m%d_%H%M%S.json")
    with open(fn, "w") as f:
        json.dump(out, f, indent=1)
    print(f"saved {fn}  (keep it: 'restore' writes P/D/I/startup/dead zone back from it)")


def _write_eeprom(bus, sid, items):
    """items: [(addr, nbytes, value)]. Torque off -> unlock -> write -> lock -> verify. Torque stays OFF
    (the STM32 turns it on at its next boot / RUN); the caller holds the tilt head."""
    bus.write(sid, ADDR_TORQUE, [0]); time.sleep(0.02)
    bus.write(sid, ADDR_LOCK, [0]); time.sleep(0.02)
    for ad, n, v in items:
        bus.write(sid, ad, [v & 0xFF] if n == 1 else [v & 0xFF, v >> 8]); time.sleep(0.02)
    bus.write(sid, ADDR_LOCK, [1]); time.sleep(0.02)
    bad = [(ad, v, _rd(bus, sid, ad, n)) for ad, n, v in items if _rd(bus, sid, ad, n) != v]
    if bad:
        sys.exit(f"ID {sid}: verify FAILED {bad} (addr, wanted, read) - run 'restore'")


def cmd_setpid(a):
    if not (1 <= a.p <= 254 and 0 <= a.d <= 254 and (a.i is None or 0 <= a.i <= 254)):
        sys.exit("P 1..254, D 0..254, I 0..254")
    bus = Bus(a.port)
    _need(bus, a.id)
    old = (_rd(bus, a.id, 21, 1), _rd(bus, a.id, 22, 1), _rd(bus, a.id, 23, 1))
    items = [(21, 1, a.p), (22, 1, a.d)] + ([(23, 1, a.i)] if a.i is not None else [])
    _write_eeprom(bus, a.id, items)
    new = (_rd(bus, a.id, 21, 1), _rd(bus, a.id, 22, 1), _rd(bus, a.id, 23, 1))
    print(f"ID {a.id}: P/D/I {old} -> {new} (EEPROM, kept after power-off). Torque is OFF now.")


def cmd_setacc(a):
    bus = Bus(a.port)
    _need(bus, a.id)
    bus.write(a.id, ADDR_ACC, [max(0, min(a.acc, 254))]); time.sleep(0.02)
    print(f"ID {a.id}: acceleration {_rd(bus, a.id, ADDR_ACC, 1)} (RAM: back to the power-up value after power-off)")


def cmd_restore(a):
    import json
    with open(a.file) as f:
        bk = json.load(f)
    bus = Bus(a.port)
    for sid, d in bk["servos"].items():
        sid = int(sid)
        _need(bus, sid)
        ee = d["eeprom_0_39"]
        items = [(ad, n, ee[ad] if n == 1 else ee[ad] | ee[ad + 1] << 8) for ad, n, _ in TUNE_REGS]
        _write_eeprom(bus, sid, items)
        print(f"ID {sid}: restored " + "  ".join(f"{name} {v}" for (_, _, name), (_, _, v) in zip(TUNE_REGS, items)))
    print("done. Torque is OFF; power-cycle or restart the STM32.")


def cmd_step(a):
    """Servo-only step response (no camera, no STM32): goal +amp then back, position polled as fast as
    the bus allows. dead = first 2-step move, t50/t90 = 50/90 % of the step, over = overshoot [steps]."""
    import statistics as st
    bus = Bus(a.port)
    spd = max(100, min(a.speed, 3400))
    for sid in a.ids:
        _need(bus, sid)
        p0 = _rd(bus, sid, ADDR_POS, 2)
        if p0 is None or not (200 <= p0 <= 3895):
            sys.exit(f"ID {sid}: position {p0} too close to the 0/4095 seam")
        goal = lambda g: bus.write(sid, ADDR_GOAL, [g & 0xFF, g >> 8, 0, 0, spd & 0xFF, spd >> 8])
        goal(p0); time.sleep(0.02)
        bus.write(sid, ADDR_TORQUE, [1]); time.sleep(0.4)
        res = []
        for k in range(a.n * 2):
            frm = p0 if k % 2 == 0 else p0 + a.amp
            to = p0 + a.amp if k % 2 == 0 else p0
            sgn = 1 if to > frm else -1
            tr = []
            t0 = time.perf_counter()
            goal(to)
            while time.perf_counter() - t0 < 0.35:
                q = bus.read(sid, ADDR_POS, 2)
                if q is not None:
                    tr.append((time.perf_counter() - t0, (q[0] | q[1] << 8) & 0x7FFF))
            time.sleep(0.25)
            mv = [(t, (x - frm) * sgn) for t, x in tr]
            f = lambda lvl: next((t * 1e3 for t, d in mv if d >= lvl), float("nan"))
            res.append((f(2), f(0.5 * a.amp), f(0.9 * a.amp), max(d for _, d in mv) - a.amp, len(tr)))
        med = [st.median(r[i] for r in res) for i in range(5)]
        print(f"  ID {sid} P {_rd(bus, sid, 21, 1)} D {_rd(bus, sid, 22, 1)}: step {a.amp} steps ({a.amp * 360 / 4096:.1f} deg) x{len(res)}"
              f"  dead {med[0]:.0f} ms  t50 {med[1]:.0f} ms  t90 {med[2]:.0f} ms  overshoot {med[3]:+.0f} steps"
              f"  (t50 min/max {min(r[1] for r in res):.0f}/{max(r[1] for r in res):.0f}, {med[4]:.0f} samples)")
    print("torque stays ON (holding).")


def cmd_pwmtest(a):
    """3rd option feasibility (no firmware change): servo in PWM mode (mode 2: duty written to
    Goal Time, bit 10 = direction), short pulses, position polled. Compares the start delay with
    position mode ('step' measured dead ~55 ms at P 64). Safety: torque limit 30 %, a pulse stops
    at once past +-max_steps from the start, mode 0 (position) is ALWAYS written back."""
    bus = Bus(a.port)
    sid = a.id
    _need(bus, sid)
    p0 = _rd(bus, sid, ADDR_POS, 2)
    mode0 = _rd(bus, sid, ADDR_MODE, 1)
    if p0 is None or not (400 <= p0 <= 3695):
        sys.exit(f"ID {sid}: position {p0} too close to the 0/4095 seam")
    pwm_w = lambda v: bus.write(sid, 44, [abs(v) & 0xFF, ((abs(v) >> 8) & 0x03) | (0x04 if v < 0 else 0)])
    res = []
    try:
        bus.write(sid, ADDR_TORQUE, [0]); time.sleep(0.02)
        bus.write(sid, 48, [300 & 0xFF, 300 >> 8]); time.sleep(0.01)       # RAM torque limit 30 %
        bus.write(sid, ADDR_LOCK, [0]); time.sleep(0.02)
        bus.write(sid, ADDR_MODE, [2]); time.sleep(0.02)
        pwm_w(0); time.sleep(0.01)
        bus.write(sid, ADDR_TORQUE, [1]); time.sleep(0.3)
        for k in range(a.n * 2):
            sgn = 1 if k % 2 == 0 else -1
            start = _rd(bus, sid, ADDR_POS, 2)
            tr = []
            t0 = time.perf_counter()
            pwm_w(sgn * a.pwm)
            while time.perf_counter() - t0 < a.ms / 1000:
                q = bus.read(sid, ADDR_POS, 2)
                if q is None:
                    continue
                x = (q[0] | q[1] << 8) & 0x7FFF
                tr.append((time.perf_counter() - t0, x))
                if sgn * (x - p0) > a.max_steps:          # only stop when moving further out
                    break
            pwm_w(0)
            time.sleep(0.3)
            mv = [(t, (x - start) * sgn) for t, x in tr]
            dead = next((t * 1e3 for t, d in mv if d >= 2), float("nan"))
            tail = [(t, d) for t, d in mv if t >= 0.6 * mv[-1][0]] if mv else []
            vel = ((tail[-1][1] - tail[0][1]) / (tail[-1][0] - tail[0][0]) * 360 / 4096) if len(tail) > 2 and tail[-1][0] > tail[0][0] else float("nan")
            res.append((dead, mv[-1][1] if mv else 0, vel))
            print(f"  pulse {k + 1}: dir {sgn:+d}  start delay {dead:5.0f} ms  moved {res[-1][1]:+4d} steps  end speed {vel:6.1f} deg/s")
            # come back towards p0 if drifted
    finally:
        pwm_w(0); time.sleep(0.02)
        bus.write(sid, ADDR_TORQUE, [0]); time.sleep(0.02)
        bus.write(sid, ADDR_MODE, [mode0 if mode0 is not None else 0]); time.sleep(0.02)
        bus.write(sid, ADDR_LOCK, [1]); time.sleep(0.02)
        bus.write(sid, 48, [1000 & 0xFF, 1000 >> 8]); time.sleep(0.01)
        m = _rd(bus, sid, ADDR_MODE, 1)
        print(f"  mode restored: {m} (0 = position). Torque OFF. Position {_rd(bus, sid, ADDR_POS, 2)} (start {p0})")
        if m != 0:
            print("  !!! mode is not 0: run  python tools\\sts_tool.py info --port ... " + str(sid))
    import statistics as st
    d = [r[0] for r in res if r[0] == r[0]]
    if d:
        print(f"  PWM {a.pwm}: start delay median {st.median(d):.0f} ms (min {min(d):.0f}, max {max(d):.0f})"
              f"  vs position mode 'step' dead ~55 ms")


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest="cmd", required=True)
    sub.add_parser("ports").set_defaults(fn=cmd_ports)
    s = sub.add_parser("scan"); s.add_argument("--port", required=True); s.set_defaults(fn=cmd_scan)
    r = sub.add_parser("read"); r.add_argument("--port", required=True); r.add_argument("id", type=int)
    r.set_defaults(fn=cmd_read)
    i = sub.add_parser("info"); i.add_argument("--port", required=True); i.add_argument("id", type=int)
    i.set_defaults(fn=cmd_info)
    t = sub.add_parser("torque"); t.add_argument("--port", required=True); t.add_argument("id", type=int)
    t.add_argument("state", choices=["on", "off"]); t.set_defaults(fn=cmd_torque)
    n = sub.add_parser("nudge"); n.add_argument("--port", required=True); n.add_argument("id", type=int)
    n.add_argument("delta", type=int); n.add_argument("--speed", type=int, default=200)
    n.set_defaults(fn=cmd_nudge)
    c = sub.add_parser("center"); c.add_argument("--port", required=True); c.add_argument("id", type=int)
    c.set_defaults(fn=cmd_center)
    w = sub.add_parser("setid"); w.add_argument("--port", required=True)
    w.add_argument("old", type=int); w.add_argument("new", type=int); w.set_defaults(fn=cmd_setid)
    g = sub.add_parser("regs"); g.add_argument("--port", required=True); g.add_argument("ids", type=int, nargs="+")
    g.set_defaults(fn=cmd_regs)
    b = sub.add_parser("backup"); b.add_argument("--port", required=True); b.add_argument("ids", type=int, nargs="+")
    b.add_argument("--out"); b.set_defaults(fn=cmd_backup)
    q = sub.add_parser("setpid"); q.add_argument("--port", required=True); q.add_argument("id", type=int)
    q.add_argument("p", type=int); q.add_argument("d", type=int); q.add_argument("i", type=int, nargs="?")
    q.set_defaults(fn=cmd_setpid)
    x = sub.add_parser("setacc"); x.add_argument("--port", required=True); x.add_argument("id", type=int)
    x.add_argument("acc", type=int); x.set_defaults(fn=cmd_setacc)
    o = sub.add_parser("restore"); o.add_argument("--port", required=True); o.add_argument("file")
    o.set_defaults(fn=cmd_restore)
    z = sub.add_parser("step"); z.add_argument("--port", required=True); z.add_argument("ids", type=int, nargs="+")
    z.add_argument("--amp", type=int, default=50); z.add_argument("--n", type=int, default=5)
    z.add_argument("--speed", type=int, default=3400); z.set_defaults(fn=cmd_step)
    w2 = sub.add_parser("pwmtest"); w2.add_argument("--port", required=True); w2.add_argument("id", type=int)
    w2.add_argument("--pwm", type=int, default=250); w2.add_argument("--ms", type=int, default=120)
    w2.add_argument("--n", type=int, default=3); w2.add_argument("--max-steps", type=int, default=150)
    w2.set_defaults(fn=cmd_pwmtest)
    a = ap.parse_args()
    a.fn(a)


if __name__ == "__main__":
    main()
