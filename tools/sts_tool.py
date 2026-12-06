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
    a = ap.parse_args()
    a.fn(a)


if __name__ == "__main__":
    main()
