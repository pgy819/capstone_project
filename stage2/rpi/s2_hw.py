"""
s2_hw.py — Stage 2 bench (RPi 5) hardware map + preflight checks.

Single source of truth for wiring: docs/PINMAP.md. Change both together.
Run before any Stage 2 bench script:  python3 -m s2_hw   (or python3 s2_hw.py)

Checks (all non-destructive, no torque):
  1. pin plan does not touch Stage 1 / reserved GPIO
  2. URT-1 serial port resolved by USB identity, never the Nucleo ST-LINK VCP
  3. servo bus is quiet (no second master, e.g. STM32 USART1 still wired to URT-1)
  4. Ping: Stage 2 IDs 3,4,5 answer; Stage 1 IDs 1,2 reported if present
  5. BNO08x present on I2C1 at 0x4A / 0x4B
"""
from __future__ import annotations

import fcntl
import os
import sys
import time

# ---------------------------------------------------------------------------
# RPi 5 40-pin header (BCM GPIO numbers)
# ---------------------------------------------------------------------------
RESERVED_GPIO = {
    0: "HAT ID_SD (AI HAT+ EEPROM)",
    1: "HAT ID_SC (AI HAT+ EEPROM)",
    14: "UART0 TXD -> STM32 PC7 (Stage 1 link, /dev/ttyAMA0)",
    15: "UART0 RXD <- STM32 PC6 (Stage 1 link)",
}
BNO_I2C_BUS = 1            # /dev/i2c-1
BNO_GPIO_SDA = 2           # pin 3
BNO_GPIO_SCL = 3           # pin 5
BNO_GPIO_RST = 17          # pin 11, active low (optional)
BNO_GPIO_INT = 27          # pin 13, H_INTN active low (optional)
BNO_ADDRS = (0x4A, 0x4B)   # AD0 low / high

# ---------------------------------------------------------------------------
# Servo bus (FE-URT-1 over USB)
# ---------------------------------------------------------------------------
BUS_BAUD = 1_000_000
STAGE1_IDS = (1, 2)        # Tilt 1, Pan 2 — never commanded from the Stage 2 bench
STAGE2_IDS = (3, 4, 5)     # legs 90, 210, 330 deg
STLINK_VID = 0x0483        # STMicroelectronics: Nucleo VCP is also /dev/ttyACMx
URT1_PORT_ENV = "S2_URT1_PORT"   # optional override, e.g. /dev/serial/by-id/usb-...

_I2C_SLAVE = 0x0703


class PreflightError(RuntimeError):
    pass


def assert_pin_plan() -> None:
    used = {
        BNO_GPIO_SDA: "BNO SDA", BNO_GPIO_SCL: "BNO SCL",
        BNO_GPIO_RST: "BNO RST", BNO_GPIO_INT: "BNO INT",
    }
    if len(used) != 4:
        raise PreflightError("duplicate GPIO in Stage 2 pin plan")
    clash = {g: (used[g], RESERVED_GPIO[g]) for g in used if g in RESERVED_GPIO}
    if clash:
        raise PreflightError(f"GPIO clash with reserved pins: {clash}")


def find_urt1_port(explicit: str | None = None) -> str:
    """Return the URT-1 device path. Refuses the ST-LINK VCP and ambiguous matches."""
    from serial.tools import list_ports

    ports = list(list_ports.comports())
    explicit = explicit or os.environ.get(URT1_PORT_ENV)
    if explicit:
        real = os.path.realpath(explicit)
        for p in ports:
            if os.path.realpath(p.device) == real and p.vid == STLINK_VID:
                raise PreflightError(f"{explicit} is the Nucleo ST-LINK VCP, not the URT-1")
        if not os.path.exists(explicit):
            raise PreflightError(f"{explicit} does not exist")
        return explicit

    cands = [p for p in ports
             if p.vid is not None and p.vid != STLINK_VID
             and ("ttyACM" in p.device or "ttyUSB" in p.device)]
    if len(cands) != 1:
        listing = ", ".join(f"{p.device}(vid={p.vid and hex(p.vid)},{p.description})" for p in ports)
        raise PreflightError(
            f"URT-1 not uniquely found ({len(cands)} candidates). Ports: {listing or 'none'}. "
            f"Set {URT1_PORT_ENV}=/dev/serial/by-id/...")
    by_id = "/dev/serial/by-id"
    if os.path.isdir(by_id):
        for name in os.listdir(by_id):
            path = os.path.join(by_id, name)
            if os.path.realpath(path) == os.path.realpath(cands[0].device):
                return path          # stable across re-plugging / enumeration order
    return cands[0].device


def bus_is_quiet(ser, window_s: float = 0.10) -> bool:
    """True if nothing arrives while we stay silent (STM32 at 500 Hz would send ~11 kB/s)."""
    ser.reset_input_buffer()
    time.sleep(window_s)
    return ser.in_waiting == 0


def _checksum(pkt) -> int:
    return (~sum(pkt[2:])) & 0xFF


def ping(ser, sid: int) -> bool:
    ser.reset_input_buffer()
    pkt = [0xFF, 0xFF, sid, 0x02, 0x01]
    pkt.append(_checksum(pkt))
    ser.write(bytes(pkt))
    ser.flush()
    resp = ser.read(6)
    return (len(resp) == 6 and resp[0] == 0xFF and resp[1] == 0xFF and resp[2] == sid
            and resp[5] == _checksum(list(resp[:5])))


def i2c_present(addr: int, bus: int = BNO_I2C_BUS) -> bool:
    """4-byte read = one SHTP header read; harmless before the driver starts."""
    dev = f"/dev/i2c-{bus}"
    if not os.path.exists(dev):
        raise PreflightError(f"{dev} missing: add 'dtparam=i2c_arm=on' to /boot/firmware/config.txt")
    fd = os.open(dev, os.O_RDWR)
    try:
        fcntl.ioctl(fd, _I2C_SLAVE, addr)
        os.read(fd, 4)
        return True
    except OSError:
        return False
    finally:
        os.close(fd)


def find_bno_addr() -> int:
    for a in BNO_ADDRS:
        if i2c_present(a):
            return a
    raise PreflightError("BNO08x not found at 0x4A/0x4B: check 3V3/GND/SDA(pin3)/SCL(pin5), PS0=PS1=GND")


def run(port: str | None = None) -> dict:
    import serial

    report: dict = {}
    assert_pin_plan()
    report["pins"] = "ok"

    report["port"] = find_urt1_port(port)
    with serial.Serial(report["port"], BUS_BAUD, timeout=0.005) as ser:
        time.sleep(0.1)
        if not bus_is_quiet(ser):
            raise PreflightError(
                "servo bus not quiet: another master is talking (STM32 USART1 PA9/PA10 still on URT-1?). "
                "Disconnect it for the Stage 2 bench.")
        report["bus_quiet"] = True
        report["stage2_ids"] = {sid: ping(ser, sid) for sid in STAGE2_IDS}
        report["stage1_ids_present"] = [sid for sid in STAGE1_IDS if ping(ser, sid)]
    missing = [s for s, ok in report["stage2_ids"].items() if not ok]
    if missing:
        raise PreflightError(f"Stage 2 servo IDs not answering: {missing}")

    report["bno_addr"] = hex(find_bno_addr())
    return report


def main() -> int:
    try:
        rep = run(sys.argv[1] if len(sys.argv) > 1 else None)
    except PreflightError as e:
        print(f"[PREFLIGHT FAIL] {e}")
        return 1
    for k, v in rep.items():
        print(f"  {k:20s} {v}")
    if rep["stage1_ids_present"]:
        print(f"  [WARN] Stage 1 IDs {rep['stage1_ids_present']} are on this bus. "
              "Bench code must address only IDs 3,4,5 (no broadcast torque/ID writes).")
    print("[PREFLIGHT OK]")
    return 0


if __name__ == "__main__":
    sys.exit(main())
