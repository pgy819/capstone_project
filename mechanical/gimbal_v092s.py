"""v0.9.2-S STANDALONE (user, 11-16): v0.9.2 without the lower stage (Stage 2), so it has to stand on a desk by itself
and carry its own electronics. v0.9.2 stays the main model; this file only adds to it.

Changes on top of v0.9.2
  1. FE-URT-1 servo driver on the top deck over the Pi: a separate open DRIVER FRAME (4 standoffs, 2 x M3 x 8 into
     the deck, board on 4 x M2.5 x 8). Kept outside the pan sweep (r 58.4 -> frame edge at r >= 61).
  2. NUCLEO-F401RE hung UPSIDE DOWN from the top deck, right over the Pi (user, 11-16: shortest wiring - Pi GPIO
     below it, FE-URT-1 just above the deck). Three standoffs grow down from the deck at the board's real M3 holes
     (read from ST's MB1136 3D model), M3 x 12 from below. The deck gap grows 55 -> 75 mm so the board, its
     downward pins and plugged jumper wires clear the AI HAT+ and the jumpers on the Pi's GPIO.
  3. Servo bus daisy chain driver -> Pan -> Tilt. The Pan -> Tilt cable rises behind the camera ribbon (same deck
     slot, widened for the plug), crosses the hub in the ribbon gap, goes up the centre hole, along the table, through
     a window in the servo arm and under the tilt-servo load plate, and up to the plug through a notch in the plate's
     back edge (the "hole in the bottom of the tilt cage").
     The gap over the hub is raised 2 -> 5 mm so a 5264 plug passes it (table and tilt axis +3 mm).
  4. Only the user's screws: M2 x 6, M2.5 x 8, M3 x 8 / 12 / 16 (+ M3 nuts). Cage bolts M3 x 10 -> M3 x 12 (ears 5 -> 7),
     camera stop screws M2 x 5 -> M2 x 6.

Camera (user, 11-30): the slide-in rails (E) were far too tight -> mount G: 4 x M2 x 6 through the camera's own holes
  into M2 nuts in hex pockets on the web's back face; no rails (board goes in from the front), 2 corner ledges.

Laser (user, 11-30): an HW-493 laser module (PCB 19 x 15, d6 brass head along the board) rides on top of the camera.
  - Tilt cradle: a 2.2 mm roof plate across the side walls (the cradle prints roof-down, so the plate is the first
    layers) + 2 bosses under it with M3 nut pockets (open toward the camera, up in print).
  - P12 laser holder: 2.2 mm base bolted to the roof with 2 x M3 x 8 (2.2 + 2.2), slotted +-1 mm along x so the
    laser's yaw can be trimmed (+-5 deg); side guides for the PCB; 2 cable-tie slots (tie around the head + board);
    tie channels under the base. Laser axis parallel to the camera axis, 27 mm above it.

Run: python gimbal_v092s.py  -> gimbal_v092s_package/ (+ .zip)"""
import csv
import json
import math
import os
import shutil
import tempfile

import cadquery as cq
import numpy as np
import trimesh

import explore_v03 as e
import gimbal_print as gp
import gimbal_v03 as g

HERE = os.path.dirname(os.path.abspath(__file__))
MODE = os.environ.get("V092S_MODE", "top")   # "top": STM32 upside down under the top deck (main), "L": plan B, on an L lobe
assert MODE in ("top", "L")
VER = "v092s" if MODE == "top" else "v092sb"
PKG = os.path.join(HERE, f"gimbal_{VER}_package")
BED = (220.0, 220.0, 200.0)
DOC = "V092S_STANDALONE.md" if MODE == "top" else "V092SB_L_DECK.md"

# ----------------------------------------------------------------------------- v0.9.2 parameters changed here
g.AX_SLOT = 5.0          # ribbon gap over the hub: 2 -> 5 so the 5264 plug of the Pan -> Tilt cable passes (4.4 thick)
g.EAR_CLAMP = 7.0        # cage ears 5 -> 7: M3 x 12 = ear 7 + deck 5 (there is no M3 x 10)
g.CAGE_BOLT_L = 12.0
g.CAM_SCREW_L = 6.0      # camera stop screws M2 x 6 (there is no M2 x 5)
g.CAM_MOUNT = "G"        # (user, 11-30) camera fixed by 4 x M2 x 6 + nuts; the slide-in rails (E) were too tight
g.BASE_GAP = 75.0 if MODE == "top" else 55.0   # top: deck gap 55 -> 75: STM32 hangs between the top deck and the Pi stack; its lowest pins
                         # end 18 mm over the AI HAT+ (room for the jumpers on the Pi GPIO), its own plugged jumpers 8 mm over it
g.LOWER_TOP = -g.DECK_T - g.BASE_GAP
gp.configure()           # v0.9.2 variant (axial); DISC_Z0 and H_TILT follow AX_SLOT

# ----------------------------------------------------------------------------- laser (user, 11-30)
LZ_PCB = (19.0, 15.0, 1.6)                 # HW-493 board (shop data 19 x 15) [VERIFY]
LZ_HEAD = (3.0, 13.0, 3.0)                 # brass head radius, length, protrusion past the board front [VERIFY]
LZ_ROOF_T, LZ_BASE_T = 2.2, 2.2            # cradle roof / holder base (M3 x 8 passes 4.4)
LZ_BOLT_X, LZ_BOLT_Y, LZ_SLOT = -8.5, 11.5, 1.0   # bolts at (x, +-y); holder slots +-1 mm along x (yaw trim)
LZ_BOSS_H = 3.0                            # boss under the roof: M3 nut pocket 3.0 deep (nut 2.4)
LZ_FRONT = 4.0                             # holder base / board front edge at x = +4 (lens front is at x 5.4)
LZ_GUIDE = (0.3, 1.4, 2.0)                 # PCB guide: clearance, wall width, height
LZ_TIES = (-14.5, 0.0)                     # cable-tie slot centres along x


def lz_z():
    """roof top, holder top (= board underside), laser axis height in the tilt frame."""
    z_roof = g.H_TILT + g.CRADLE_HALF_Z + LZ_ROOF_T
    z_base = z_roof + LZ_BASE_T
    return z_roof, z_base, z_base + LZ_PCB[2] + LZ_HEAD[0]


def cradle_laser_mod(cr):
    """Roof plate over the side walls + 2 nut bosses under it (between the walls, above the camera)."""
    z1 = g.H_TILT + g.CRADLE_HALF_Z
    roof = g.box(g.CRADLE_X0, g.CRADLE_X1, -g.CRADLE_HALF_Y, g.CRADLE_HALF_Y, z1 - 0.01, z1 + LZ_ROOF_T)
    cr = cr.union(roof.edges("|Z").fillet(1.5))
    for sy in (-1, 1):
        x, y = LZ_BOLT_X, sy * LZ_BOLT_Y
        boss = g.cyl_z(4.2, z1 - LZ_BOSS_H, z1 + 0.01, x, y).intersect(
            g.box(-50, 50, -(g.CRADLE_HALF_Y - 0.01), g.CRADLE_HALF_Y - 0.01, -50, 300))
        cr = cr.union(boss)
        cr = cr.cut(g.hex_z(g.NUT_POCKET_AF, z1 - LZ_BOSS_H - 0.01, z1, x, y, 90.0))
        cr = cr.cut(g.cyl_z(1.7, z1 - LZ_BOSS_H - 1, z1 + LZ_ROOF_T + 1, x, y))
    return cr


def laser_holder():
    z_roof, z_base, _ = lz_z()
    lx, ly, lt = LZ_PCB
    x0 = max(g.CRADLE_X0, LZ_FRONT - lx)                      # base length = roof (board hangs out at the back)
    b = g.box(x0, LZ_FRONT, -(LZ_BOLT_Y + 3.5), LZ_BOLT_Y + 3.5, z_roof, z_base).edges("|Z").fillet(2.0)
    c, gw, gh = LZ_GUIDE
    for sy in (-1, 1):                                        # PCB side guides
        ya, yb = sorted((sy * (ly / 2 + c), sy * (ly / 2 + c + gw)))
        b = b.union(g.box(x0 + 1.0, LZ_FRONT, ya, yb, z_base - 0.01, z_base + gh))
    for sy in (-1, 1):                                        # bolt slots along x (yaw trim)
        y = sy * LZ_BOLT_Y
        sl = g.box(LZ_BOLT_X - LZ_SLOT, LZ_BOLT_X + LZ_SLOT, y - 1.7, y + 1.7, z_roof - 1, z_base + 1)
        sl = sl.union(g.cyl_z(1.7, z_roof - 1, z_base + 1, LZ_BOLT_X - LZ_SLOT, y)).union(
            g.cyl_z(1.7, z_roof - 1, z_base + 1, LZ_BOLT_X + LZ_SLOT, y))
        b = b.cut(sl)
    yt = ly / 2 + c + gw + 1.2                                # tie slots just outside the guides
    for xt in LZ_TIES:
        xt = min(max(xt, x0 + 2.5), LZ_FRONT - 2.5)
        for sy in (-1, 1):
            b = b.cut(g.box(xt - 1.5, xt + 1.5, sy * yt - 1.0, sy * yt + 1.0, z_roof - 1, z_base + 1))
        b = b.cut(g.box(xt - 1.5, xt + 1.5, -yt - 1.0, yt + 1.0, z_roof - 1, z_roof + 1.2))   # tie channel underneath
    return b


def laser_model():
    """HW-493: board on the holder, brass head along it pointing +x, 3 pins + plugs out the back (keep-out)."""
    _, z_base, z_ax = lz_z()
    lx, ly, lt = LZ_PCB
    r, hl, hp = LZ_HEAD
    m = g.box(LZ_FRONT - lx, LZ_FRONT, -ly / 2, ly / 2, z_base, z_base + lt)
    m = m.union(g.cyl_x(r, LZ_FRONT + hp - hl, LZ_FRONT + hp, z_ax - 0.3, 0.0))   # head sits 0.3 into the board (no tangent edge)
    m = m.union(g.box(LZ_FRONT - lx - 16.0, LZ_FRONT - lx + 0.5, -4.0, 4.0, z_base + 0.2, z_base + lt + 2.5))
    return m


# ----------------------------------------------------------------------------- new parameters
# FE-URT-1 (catalogue: 55.8 x 36.6 x 11.5, mounting 48.8 x 28.8; hole size not published -> M2.5 passes either)
DRV_L, DRV_W, DRV_H = 55.8, 36.6, 11.5
DRV_HOLE = (28.8 / 2, 48.8 / 2)            # half spacing along x (board width) and y (board length)
DRV_X = -79.5                              # board centre on the deck (long side along y)
FRAME_T, FRAME_BAR, FRAME_SO = 3.0, 8.0, 6.0   # frame base, bar width, standoff height above the base
DRV_DECK_SCREWS = [(DRV_X - DRV_HOLE[0], 0.0), (DRV_X + DRV_HOLE[0], 0.0)]   # on the solid rib between the vent rows
TOP_WIRE_HOLE = (DRV_X, 47.5 if MODE == "top" else -47.5, 20.0, 7.0)   # driver wires down through the top deck (x, y, w, h)

# NUCLEO-64 (MB1136): from ST's 3D model (NUCLEO-F411RE, same board): PCB x -43.89..26.11, y -2.5..80 (70 x 82.5),
# M3 holes (oval 3.3 x 4.9 along y) at (0, 0), (15.24, 50.8), (-33.02, 52.07); mini USB at the y = 80 edge.
NUC_PCB = (-43.89, 26.11, -2.5, 80.0)
NUC_HOLES = [(0.0, 0.0), (15.24, 50.8), (-33.02, 52.07)]
NUC_BLOCKS = [   # (x0, x1, y0, y1, z0, z1) in board coordinates, PCB from z -0.75 to 0.75
    (-41.91, -36.83, 1.27, 49.53, -8.79, 9.17), (19.05, 24.13, 1.27, 49.53, -8.79, 9.17),     # morpho (pins both sides)
    (14.03, 16.45, 1.02, 48.77, 0.75, 9.29), (-34.23, -31.81, 1.02, 39.62, 0.75, 9.29),       # arduino headers
    (-1.78, 8.12, 72.47, 81.47, 0.75, 4.79),                                                  # mini USB
    (-20.91, -15.91, 57.74, 69.24, 0.75, 4.29), (-20.15, 2.37, 47.8, 53.8, 0.75, 11.49),     # ST-LINK MCU, buttons
    (-22.86, -20.32, 68.57, 78.75, -1.76, 9.17), (-36.32, -34.8, 57.66, 71.88, -1.76, 9.17),  # CN2, CN4 (SWD)
]
# upside down (component side facing the Pi): flipped about the board's y axis, long side along the deck's y,
# mini USB at the +Y edge (same side as the Pi's USB-A ports)
NUC_CX = -71.89         # deck x = NUC_CX - x_board  -> x -98.0 .. -28.0
NUC_CY = -38.75         # deck y = y_board + NUC_CY  -> y -41.25 .. +41.25
NUC_SO = 9.5            # standoffs under the deck (the board's back-side morpho pins stand 8.0 up)
PLUG_ROOM = 21.0        # under the component face: header 9.3 + female jumper housing + bend
# plan B (MODE "L", team's choice): the lower deck grows an L lobe on its -Y side (behind the Pi's PCIe end, away from
# the HDMI plugs and the USB-A ports); the board lies on it component side up, long side along x, USB to the back
NUC_L_C1, NUC_L_C2 = -18.0, -83.11   # deck x = C1 - y_board (-98 .. -15.5), deck y = x_board + C2 (-127 .. -57)
NUC_L_SO = 10.0          # standoffs on the lobe (back-side morpho pins 8.0)
LOBE = (-100.0, -12.0, -131.0)       # lobe x0, x1, outer y (inner side is the deck edge y = -55)

# Pan -> Tilt bus cable
BUS_T, BUS_W = 1.6, 3.8                      # 3-core servo cable
PLUG = (10.0, 4.5, 6.5)                      # 5264-3P housing w x t x l [VERIFY]
BUS_RISE_X = g.AX_RISE_X + 1.0 + BUS_T / 2   # riser right behind the camera ribbon
ARM_WIN = (11.0, 6.0)                        # window in the servo arm plate under the load plate (w x h)
PLATE_NOTCH = (11.0, 3.5)                    # notch in the back edge of the load plate (w x depth)


def z_nuc_mid():
    """Board mid-plane (board z = 0)."""
    if MODE == "L":
        return g.LOWER_TOP + NUC_L_SO + 0.75
    return -g.DECK_T - NUC_SO - 0.75


def nuc_to_deck(xb, yb):
    if MODE == "L":
        return NUC_L_C1 - yb, xb + NUC_L_C2
    return NUC_CX - xb, yb + NUC_CY


def nuc_box(x0, x1, y0, y1, z0, z1):
    (xa, ya), (xb, yb) = nuc_to_deck(x0, y0), nuc_to_deck(x1, y1)
    zm = z_nuc_mid()
    if MODE == "L":                                   # component side up
        return g.box(min(xa, xb), max(xa, xb), min(ya, yb), max(ya, yb), zm + z0, zm + z1)
    return g.box(min(xa, xb), max(xa, xb), min(ya, yb), max(ya, yb), zm - z1, zm - z0)


def nuc_plug_keepout():
    """Jumper plugs on the downward-facing headers (both morpho rows, both arduino rows)."""
    zm = z_nuc_mid()
    k = None
    for b in NUC_BLOCKS[:4]:
        x0, x1, y0, y1 = b[:4]
        (xa, ya), (xb, yb) = nuc_to_deck(x0 - 0.5, y0), nuc_to_deck(x1 + 0.5, y1)
        za, zb = (zm + 0.75, zm + 0.75 + PLUG_ROOM) if MODE == "L" else (zm - 0.75 - PLUG_ROOM, zm - 0.75)
        bx = g.box(min(xa, xb), max(xa, xb), min(ya, yb), max(ya, yb), za, zb)
        k = bx if k is None else k.union(bx)
    return k


# ----------------------------------------------------------------------------- bought-part envelopes
def nucleo_model():
    m = nuc_box(*NUC_PCB, -0.75, 0.75).edges("|Z").fillet(1.0)
    for b in NUC_BLOCKS:
        m = m.union(nuc_box(*b))
    for hx, hy in NUC_HOLES:
        x, y = nuc_to_deck(hx, hy)
        m = m.cut(g.cyl_z(1.6, z_nuc_mid() - 20, z_nuc_mid() + 20, x, y))
    return m


def driver_model():
    z0 = FRAME_T + FRAME_SO
    pcb = g.box(DRV_X - DRV_W / 2, DRV_X + DRV_W / 2, -DRV_L / 2, DRV_L / 2, z0, z0 + 1.6)
    top = g.box(DRV_X - DRV_W / 2 + 7, DRV_X + DRV_W / 2 - 7, -DRV_L / 2, DRV_L / 2, z0 + 1.6, z0 + DRV_H - 1.5)   # hole strips kept free
    m = pcb.union(top)
    for sx in (1, -1):
        for sy in (1, -1):
            m = m.cut(g.cyl_z(1.5, z0 - 1, z0 + 2, DRV_X + sx * DRV_HOLE[0], sy * DRV_HOLE[1]))
    return m


# ----------------------------------------------------------------------------- new printed parts
def driver_frame():
    """Open frame on the top deck: two long bars under the board's hole lines, two cross bars, four standoffs.
    Prints flat (base on the plate). The vents under it stay open between the bars."""
    hx, hy = DRV_HOLE
    b = FRAME_BAR / 2
    f = None
    for sx in (1, -1):
        bar = g.box(DRV_X + sx * hx - b, DRV_X + sx * hx + b, -hy - b, hy + b, 0, FRAME_T)
        f = bar if f is None else f.union(bar)
    for sy in (1, -1):
        f = f.union(g.box(DRV_X - hx - b, DRV_X + hx + b, sy * hy - b, sy * hy + b, 0, FRAME_T))
    f = f.edges("|Z").fillet(1.5)
    for sx in (1, -1):
        for sy in (1, -1):
            x, y = DRV_X + sx * hx, sy * hy
            f = f.union(g.cyl_z(3.2, FRAME_T - 0.01, FRAME_T + FRAME_SO, x, y))
            f = f.union(cq.Workplane("XY").workplane(offset=FRAME_T - 0.01).center(x, y).circle(4.5)
                        .workplane(offset=1.3).circle(3.2).loft())
            f = f.cut(g.cyl_z(g.M25_PILOT_R, -1, FRAME_T + FRAME_SO + 1, x, y))       # M2.5 self-taps
    for x, y in DRV_DECK_SCREWS:
        f = f.cut(g.cyl_z(1.7, -1, FRAME_T + 1, x, y))
    return f


# ----------------------------------------------------------------------------- changes to v0.9.2 parts
def top_deck_mod(deck):
    hw = PLUG[0] / 2 + 0.5
    deck = deck.cut(g.box(-BUS_RISE_X - PLUG[1] / 2 - 0.5, -g.AX_RISE_X + 1.0, -hw, hw, -g.DECK_T - 1, 1))   # plug passes
    x, y, w, h = TOP_WIRE_HOLE
    deck = deck.cut(g.box(x - w / 2, x + w / 2, y - h / 2, y + h / 2, -g.DECK_T - 1, 1).edges("|Z").fillet(h / 2 - 0.01))
    for x, y in DRV_DECK_SCREWS:
        deck = deck.cut(g.cyl_z(g.PILOT_R, -g.DECK_T - 1, 1, x, y))
    if MODE == "L":
        return deck
    # STM32 standoffs hanging from the underside (they print standing: the deck prints top face down); the vent slots
    # are filled back in round each standoff so it grows from solid deck
    zs = -g.DECK_T - NUC_SO
    for hx, hy in NUC_HOLES:
        x, y = nuc_to_deck(hx, hy)
        deck = deck.union(g.cyl_z(5.5, -g.DECK_T, 0, x, y))
        deck = deck.union(g.cyl_z(3.5, zs, -g.DECK_T + 0.01, x, y))
        deck = deck.union(cq.Workplane("XY").workplane(offset=-g.DECK_T - 1.5).center(x, y).circle(3.5)
                          .workplane(offset=1.51).circle(5.0).loft())
        deck = deck.cut(g.cyl_z(g.PILOT_R, zs - 1, -1.0, x, y))                 # M3 self-taps, 1 mm top skin kept
    return deck


def lower_deck_L(deck):
    """Plan B: L lobe on the lower deck's -Y side carrying the Nucleo (component side up) on 3 standoffs."""
    zb = g.LOWER_TOP - g.LOWER_T
    x0, x1, yo = LOBE
    outline = g.box(g.DECK_X0, g.DECK_X1, -g.DECK_Y / 2, g.DECK_Y / 2, zb, g.LOWER_TOP).union(
        g.box(x0, x1, yo, -g.DECK_Y / 2 + 1.0, zb, g.LOWER_TOP)).edges("|Z").fillet(6.0)
    deck = deck.union(outline.cut(g.box(g.DECK_X0 - 1, g.DECK_X1 + 1, -g.DECK_Y / 2 + 0.5, g.DECK_Y / 2 + 1, zb - 1, g.LOWER_TOP + 1)))
    zt = g.LOWER_TOP
    for hx, hy in NUC_HOLES:
        x, y = nuc_to_deck(hx, hy)
        deck = deck.union(g.cyl_z(3.5, zt - 0.01, zt + NUC_L_SO, x, y))
        deck = deck.union(cq.Workplane("XY").workplane(offset=zt - 0.01).center(x, y).circle(5.0).workplane(offset=1.5).circle(3.5).loft())
        deck = deck.cut(g.cyl_z(g.PILOT_R, zb + 1.0, zt + NUC_L_SO + 1, x, y))       # M3 self-taps, 1 mm bottom skin kept
    return deck


def arm_servo_mod(arm):
    """Window through the arm plate (and its gussets) right under the load plate, notch in the plate's back edge."""
    z_bot = g.H_TILT - (g.SV_L - g.SV_SHAFT_FROM_END)
    z_plate = z_bot - g.CH_SHELF
    w, h = ARM_WIN
    z1 = z_plate - 0.8
    win = g.box(-w / 2, w / 2, g.Y_SRV_OUT - g.ARM_T_SERVO - 8.0, g.Y_SRV_OUT + 1.0, z1 - h, z1)
    arm = arm.cut(win.edges("|Y").fillet(1.5))
    y_back = g.Y_SRV_OUT + g.SV_H + g.CH_CLR
    nw, nd = PLATE_NOTCH
    arm = arm.cut(g.box(-nw / 2, nw / 2, y_back + g.CH_LIP - nd, y_back + g.CH_LIP + 1, z_plate - 1, z_bot + 0.01).edges("|Z").fillet(1.0))
    return arm


# ----------------------------------------------------------------------------- fasteners of the new joints
def screw(p, d, length, head_d, head_h, shank_r):
    """Socket-head screw, head seat at p, shank along unit axis d (only +-Z used here)."""
    x, y, z = p
    sg = 1 if d[2] > 0 else -1
    g.note_screw(p, d, length)
    head = g.cyl_z(head_d / 2, *sorted((z, z - sg * head_h)), x, y)
    shank = g.cyl_z(shank_r, *sorted((z, z + sg * length)), x, y)
    return head.union(shank)


def fasteners_sa():
    out = []
    for x, y in DRV_DECK_SCREWS:                                     # frame -> deck: M3 x 8 (3 + 5)
        out.append(screw((x, y, FRAME_T), (0, 0, -1), 8.0, 5.5, 3.0, 1.5))
    z_pcb_top = FRAME_T + FRAME_SO + 1.6
    for sx in (1, -1):                                               # driver -> frame: M2.5 x 8
        for sy in (1, -1):
            out.append(screw((DRV_X + sx * DRV_HOLE[0], sy * DRV_HOLE[1], z_pcb_top), (0, 0, -1), 8.0, g.M25_HEAD_D, g.M25_HEAD_H, 1.25))
    for hx, hy in NUC_HOLES:                                         # Nucleo -> standoffs: M3 x 12 (1.6 + 10.4)
        x, y = nuc_to_deck(hx, hy)
        if MODE == "L":                                              # from above, into the lobe standoffs
            out.append(screw((x, y, z_nuc_mid() + 0.75), (0, 0, -1), 12.0, 5.5, 3.0, 1.5))
        else:                                                        # from below, into the top-deck standoffs
            out.append(screw((x, y, z_nuc_mid() - 0.75), (0, 0, 1), 12.0, 5.5, 3.0, 1.5))
    f = out[0]
    for s in out[1:]:
        f = f.union(s)
    return f


# ----------------------------------------------------------------------------- cables
def bus_fixed(t=BUS_T):
    """Fixed part of the Pan -> Tilt cable (riser behind the ribbon, leg over the ribbon, first bit up the axis)."""
    hw = BUS_W / 2
    z_leg = g.AX_LEG_Z0 + 0.4
    rise = g.box(-BUS_RISE_X - t / 2, -BUS_RISE_X + t / 2, -hw, hw, -g.DECK_T - 30, z_leg + t)
    leg = g.box(-BUS_RISE_X, 0, -hw, hw, z_leg, z_leg + t)
    return rise.union(leg)


def routes():
    R = g.cable_routes_axial()
    zl = g.AX_LEG_Z0 + 1.2
    pan_conn = (g.SV_CONN_X, 0, g.SV_TOP - g.SV_H - 2.0 - g.SV_PLUG / 2)
    cx, cy, cz = g.tilt_conn_point()
    z_bot = g.H_TILT - (g.SV_L - g.SV_SHAFT_FROM_END)
    z_tab = g.DISC_Z0 + g.DISC_T
    y_back = g.Y_SRV_OUT + g.SV_H + g.CH_CLR
    z_win = z_bot - g.CH_SHELF - 0.8 - ARM_WIN[1] / 2
    R["Pan->Tilt servo bus"] = [pan_conn, (g.SV_CONN_X, -4, -42), (-BUS_RISE_X, -4, -40), (-BUS_RISE_X, 0, -g.DECK_T - 2),
                                (-BUS_RISE_X, 0, zl), (0, 0, zl), (0, 0, z_tab + 2), (0, 12, z_tab + 1.5), (0, 18, z_win),
                                (0, 35, z_bot - g.CH_SHELF - 1.5), (0, y_back + 1.5, z_bot - g.CH_SHELF - 1.0),
                                (0, y_back + 1.5, cz - 6), (cx, cy, cz)]
    del R["tilt servo bus"]
    tx, ty, _, _ = TOP_WIRE_HOLE
    drv_port = (DRV_X, DRV_L / 2, FRAME_T + FRAME_SO + 6)
    sg = 1 if ty > 0 else -1
    drv_port = (DRV_X, sg * DRV_L / 2, FRAME_T + FRAME_SO + 6)
    R["driver->Pan servo bus"] = [drv_port, (tx, ty, 2), (tx, ty, -g.DECK_T - 3), (tx, sg * 49, -12), (-20, sg * 30, -12),
                                  (g.SV_L - g.SV_SHAFT_FROM_END + 6, sg * 18, -20), (g.SV_L - g.SV_SHAFT_FROM_END + 6, 0, pan_conn[2]), pan_conn]
    zh = z_nuc_mid() - 0.75 - 14.0                                  # jumper housing ends under the board
    zw = z_nuc_mid() - 0.75 - 18.0
    mx, my = nuc_to_deck(21.6, 40.0)                                 # CN10 (USART6 PC6/PC7)
    R["STM32<->driver UART"] = [(mx, my, zh), (mx, my, zw), (mx - 6, 44, zw), (tx, ty, -g.DECK_T - 3), (tx, ty, 2),
                                (DRV_X + 10, DRV_L / 2, FRAME_T + FRAME_SO + 4)]
    hat_top = g.LOWER_TOP + g.PI_STANDOFF + g.PI_STACK_H
    gx, gy = g.pi_to_deck(sum(g.PI_GPIO_X) / 2, g.PI_W - 3)
    px, py = nuc_to_deck(21.6, 20.0)                                 # CN10 (USART1 PA9/PA10), right over the Pi's GPIO edge
    R["STM32<->Pi UART"] = [(gx, gy, hat_top + 2), (gx, gy, hat_top + 6), (px, py, zw), (px, py, zh)]
    ux, uy = nuc_to_deck(3.2, 81.5)
    R["STM32 USB (ST-LINK)"] = [(ux, uy, z_nuc_mid() - 3), (ux, 50, z_nuc_mid() - 3), (ux, 52, hat_top - 6), (-80, 48, hat_top - 12)]
    if MODE == "L":                                                  # board on the lobe, headers face up
        zh = z_nuc_mid() + 0.75 + 14.0
        zw = z_nuc_mid() + 0.75 + 18.0
        cx10, cy10 = nuc_to_deck(21.6, 40.0)                         # CN10, the inner row (next to the deck edge)
        R["STM32<->driver UART"] = [(cx10, cy10, zh), (cx10, cy10, zw), (tx, -58, -10), (tx, ty, -g.DECK_T - 3), (tx, ty, 2),
                                    (DRV_X + 10, -DRV_L / 2, FRAME_T + FRAME_SO + 4)]
        px, py = nuc_to_deck(21.6, 20.0)
        R["STM32<->Pi UART"] = [(gx, gy, hat_top + 2), (gx, gy, hat_top + 8), (gx + 4, -50, hat_top + 6), (px, -58, zw), (px, py, zw), (px, py, zh)]
        R["STM32 USB (ST-LINK)"] = [(ux, uy, z_nuc_mid() + 3), (g.DECK_X0 - 8, uy, z_nuc_mid() + 3), (g.DECK_X0 - 8, 60, hat_top - 6),
                                    (-80, 60, hat_top - 12), (-80, 48, hat_top - 12)]
    del R["servo bus to STM32"], R["UART to STM32"]
    return R


# ----------------------------------------------------------------------------- assembly
def build():
    real_chamfer = g.chamfer_holes
    g.chamfer_holes = lambda wp, name="part", mates=(): wp          # chamfer once, at the end, with every screw known
    try:
        parts, keepouts, _ = g.build(export=False)
        yoke, a, b, c = g.turntable_yoke()
        tt, arm_s, arm_i = gp.split_yoke(yoke, a, b, c)
    finally:
        g.chamfer_holes = real_chamfer
    fsa = fasteners_sa()                                               # adds the new screws to g.SCREWS
    P = {}
    P["lower_deck"] = (lower_deck_L(parts["lower_deck"][0]) if MODE == "L" else parts["lower_deck"][0], True, "base")
    P["top_deck"] = (top_deck_mod(parts["top_deck"][0]), True, "base")
    P["pan_cage"] = (parts["pan_cage"][0], True, "base")
    P["driver_frame"] = (driver_frame(), True, "base")
    P["turntable"] = (tt, True, "pan")
    P["arm_servo"] = (arm_servo_mod(arm_s), True, "pan")
    P["arm_idle"] = (arm_i, True, "pan")
    P["tilt_cradle"] = (cradle_laser_mod(parts["tilt_cradle"][0]), True, "tilt")
    P["laser_holder"] = (laser_holder(), True, "tilt")
    for n in ("pan_servo", "pi5_stack"):
        P[n] = (parts[n][0], False, "base")
    P["nucleo_f401re"] = (nucleo_model(), False, "base")
    P["fe_urt_1"] = (driver_model(), False, "base")
    for n in ("pan_horn", "tilt_servo"):
        P[n] = (parts[n][0], False, "pan")
    for n in ("tilt_horn", "camera"):
        P[n] = (parts[n][0], False, "tilt")
    P["laser_hw493"] = (laser_model(), False, "tilt")
    P["fasteners_base"] = (parts["fasteners_base"][0], False, "base")
    P["fasteners_sa"] = (fsa, False, "base")
    P["fasteners_pan"] = (parts["fasteners_pan"][0], False, "pan")
    P["fasteners_tilt"] = (parts["fasteners_tilt"][0], False, "tilt")
    horn = parts["pan_horn"][0].val()
    printed = [n for n, v in P.items() if v[1]]
    for n in printed:
        mates = [P[m][0].val() for m in P if m != n and not m.startswith("fasteners")]
        if n == "turntable":
            mates = [P["arm_servo"][0].val(), P["arm_idle"][0].val(), horn]
        P[n] = (g.chamfer_holes(P[n][0], n, mates),) + P[n][1:]
    keepouts["keepout pan servo plugs"] = g.servo_conn_keepout_z_up().translate((0, 0, g.SV_TOP))
    keepouts["keepout STM32 jumper plugs"] = nuc_plug_keepout()
    return P, keepouts


EXPECTED = {
    ("pan_servo", "pan_horn"), ("turntable", "pan_horn"), ("tilt_servo", "tilt_horn"), ("tilt_cradle", "tilt_horn"),
    ("tilt_cradle", "camera"), ("arm_idle", "tilt_cradle"), ("turntable", "arm_servo"), ("turntable", "arm_idle"),
    ("pan_horn", "fasteners_pan"), ("turntable", "fasteners_pan"), ("arm_servo", "fasteners_pan"), ("arm_idle", "fasteners_pan"),
    ("camera", "fasteners_tilt"), ("tilt_cradle", "fasteners_tilt"),
    ("tilt_cradle", "laser_holder"), ("laser_holder", "laser_hw493"),
    ("pi5_stack", "fasteners_base"), ("lower_deck", "fasteners_base"), ("top_deck", "fasteners_base"), ("pan_cage", "fasteners_base"),
    ("fe_urt_1", "fasteners_sa"), ("driver_frame", "fasteners_sa"), ("top_deck", "fasteners_sa"),
    ("nucleo_f401re", "fasteners_sa"), ("nucleo_f401re", "keepout STM32 jumper plugs"), ("fasteners_sa", "keepout STM32 jumper plugs"),
    ("top_deck", "pan_cage"), ("top_deck", "driver_frame"), ("driver_frame", "fe_urt_1"),
    ("top_deck", "nucleo_f401re"), ("lower_deck", "nucleo_f401re"), ("lower_deck", "fasteners_sa"), ("lower_deck", "pi5_stack"),
}


def checks(P, K):
    M = {n: e.mesh("sa_" + n, v[0]) for n, v in P.items()}
    KM = {n: e.mesh("sa_" + n, v) for n, v in K.items()}
    res = {"static": [], "touching_by_design_mm3": {}}
    allm = {**M, **KM}
    names = list(allm)
    for i, a in enumerate(names):
        for b in names[i + 1:]:
            if a.startswith("keepout") and b.startswith("keepout"):
                continue
            v = e.overlap(allm[a], allm[b])
            if (a, b) in EXPECTED or (b, a) in EXPECTED:
                if v > 0.5:
                    res["touching_by_design_mm3"][f"{a} x {b}"] = round(v, 1)
                continue
            if v > 0.5:
                res["static"].append(f"{a} x {b} {v:.1f} mm3")
    # screws must sit in holes: fastener volume inside a printed part = self-tapping threads only (shank r 1.5 in a
    # pilot of r 1.3 / 1.05) -> report the worst ratio of overlap to the thread ring a pilot would explain
    pan = [n for n, v in P.items() if v[2] in ("pan", "tilt") and n != "pan_horn" and not n.startswith("laser")]
    # laser parts touch the cradle roof (shared faces would spoil the union): their pan sweep radius is reported apart
    res["laser_max_r_mm"] = round(float(max(np.hypot(M[n].vertices[:, 0], M[n].vertices[:, 1]).max()
                                            for n in P if n.startswith("laser"))), 1)
    base = [n for n, v in P.items() if v[2] == "base" and n not in ("pan_servo",) and not n.startswith("fasteners")]
    mp = trimesh.boolean.union([M[n] for n in pan] + [KM["keepout tilt servo plugs"]])
    mb = trimesh.boolean.union([M[n] for n in base] + [KM[k] for k in KM if "tilt" not in k])
    res["pan_overlap_max_mm3"] = round(max(e.overlap(e.rot(mp, s * d, [0, 0, 1], [0, 0, 0]), mb)
                                           for d in (15, 45, 90, 125, 135) for s in (-1, 1)), 2)
    # clearance from the swept pan group to the new driver frame + board
    drv = trimesh.util.concatenate([M["driver_frame"], M["fe_urt_1"]])
    rr = np.hypot(mp.vertices[:, 0], mp.vertices[:, 1])
    low = mp.vertices[:, 2] < drv.bounds[1][2] + 2
    res["pan_sweep_r_below_driver_top_mm"] = round(float(rr[low].max()), 1)
    res["driver_min_r_mm"] = round(float(np.hypot(drv.vertices[:, 0], drv.vertices[:, 1]).min()), 1)
    # cables crossing the pan joint (camera ribbon + Pan->Tilt bus) against everything that turns
    rib = trimesh.boolean.union([e.mesh("fpc_fixed", g.fpc_fixed()), e.mesh("bus_fixed", bus_fixed())])
    pts = rib.sample(30000)
    # (11-30) only the pan group below the tilt axis can reach the fixed cables; the tilt group (cradle + roof, camera,
    # laser) sits ~80 mm above them and only made the ray test run out of memory
    mpc = trimesh.boolean.union([M[n] for n in pan if P[n][2] == "pan"])
    assert rib.bounds[1][2] < g.H_TILT - g.CRADLE_HALF_Z - 30
    # (11-30) boolean overlap instead of point-in-mesh rays (the ray test ran out of memory on this machine)
    free = [d for d in range(-180, 181, 5) if e.overlap(e.rot(mpc, d, [0, 0, 1], [0, 0, 0]), rib) < 0.01]
    res["pan_cable_free_deg"] = [min(free), max(free)]
    res["pan_soft_limit_deg"] = g.PAN_SOFT_LIMIT
    assert min(free) <= -g.PAN_SOFT_LIMIT and max(free) >= g.PAN_SOFT_LIMIT, "cables block the pan range"
    res["cable_vs_fixed_mm3"] = round(e.overlap(rib, trimesh.boolean.union([M[n] for n in ("pan_cage", "pan_servo", "top_deck")])), 2)
    tg = trimesh.boolean.union([M[n] for n in ("tilt_cradle", "camera", "tilt_horn", "fasteners_tilt")])
    tgl = [M["laser_holder"], M["laser_hw493"]]               # laser parts checked one by one (they touch the roof)
    fixed = trimesh.boolean.union([M[n] for n in ("turntable", "arm_servo", "arm_idle", "tilt_servo")] + [KM["keepout tilt servo plugs"]])
    base0 = e.overlap(tg, fixed)

    def ov(d):
        return e.overlap(e.rot(tg, d, [0, 1, 0], [0, 0, g.H_TILT]), fixed) - base0 + sum(
            e.overlap(e.rot(m, d, [0, 1, 0], [0, 0, g.H_TILT]), fixed) for m in tgl)
    per = {d: round(ov(d), 2) for d in range(-90, 91, 5)}
    res["tilt_overlap_max_mm3"] = max(per.values())
    res["tilt_overlap_by_deg"] = {k: v for k, v in per.items() if v > 0.5}
    res["tilt_free_deg"] = [max(d for d in per if d < 0 and per[d] > 0.5) + 5 if any(d < 0 and per[d] > 0.5 for d in per) else -90,
                            min(d for d in per if d > 0 and per[d] > 0.5) - 5 if any(d > 0 and per[d] > 0.5 for d in per) else 90]
    lzm = trimesh.util.concatenate([M["laser_holder"], M["laser_hw493"]])
    res["laser_fov_blocked"] = round(e.fov_blocked(lzm, 0), 4)
    res["laser_axis_over_camera_axis_mm"] = round(lz_z()[2] - g.H_TILT, 1)
    # plug passes: arm window and plate notch against the 5264 housing
    res["arm_window_mm"] = list(ARM_WIN)
    res["plate_notch_mm"] = list(PLATE_NOTCH)
    res["hub_gap_mm"] = g.AX_SLOT
    res["plug_mm"] = list(PLUG)
    R = routes()
    res["cable_mm"] = {k: round(g.length(v)) for k, v in R.items()}
    res["fpc_budget_mm"] = g.FPC_BUDGET
    assert res["cable_mm"]["camera FPC"] <= g.FPC_BUDGET
    selfm = trimesh.util.concatenate([M[n] for n in ("turntable", "arm_servo", "arm_idle", "tilt_servo", "fasteners_pan")])
    basem = trimesh.util.concatenate([M[n] for n in base + ["pi5_stack", "nucleo_f401re", "fe_urt_1"]])
    res["fov_self"] = {t: round(e.fov_blocked(selfm, t), 4) for t in (-30, 0, 30)}
    res["fov_base"] = {f"{p},{t}": round(e.fov_blocked(basem, t, p), 4) for p in (0, 90, 180) for t in (-30, 0)}
    zd = g.LOWER_TOP - g.LOWER_T
    res["heights_mm"] = {"desk_to_top_deck_top": round(-zd, 1), "desk_to_tilt_axis": round(g.H_TILT - zd, 1),
                         "H_TILT_over_deck": g.H_TILT, "DISC_Z0": g.DISC_Z0, "BASE_GAP": g.BASE_GAP}
    # STM32 envelope + plugged jumpers above the AI HAT+
    pi_top = g.LOWER_TOP + g.PI_STANDOFF + g.PI_STACK_H
    if MODE == "top":
        res["stm32_plugs_to_hat_top_mm"] = round(float(KM["keepout STM32 jumper plugs"].bounds[0][2] - pi_top), 1)
        res["stm32_board_to_hat_top_mm"] = round(float(M["nucleo_f401re"].bounds[0][2] - pi_top), 1)
        res["pi_gpio_jumpers_mm"] = 18.0
    else:
        bb = M["lower_deck"].bounds
        res["footprint_mm"] = [round(float(v), 1) for v in bb[1][:2] - bb[0][:2]]
        res["stm32_plugs_top_to_top_deck_underside_mm"] = None   # lobe is outside the top deck: open above
    res["screws"] = SCREW_TABLE
    res["chamfers"] = {k: v for k, v in g.CHAMFER_LOG.items()}
    res["volumes_cm3"] = {n: round(M[n].volume / 1000, 1) for n, v in P.items() if v[1]}
    return res


SCREW_TABLE = {   # every screw of this variant, all from the user's stock (M2 x 6, M2.5 x 8, M3 x 8/12/16, M3 nuts)
    "M3 x 12": "cage 4 (ear 7 + deck 5), lap joints 4 (+nut), arms 4 (+nut), Nucleo 3 = 15",   # same in plan B
    "M3 x 8": "driver frame -> top deck 2, laser holder -> cradle roof 2 = 4",
    "M3 nut": "lap joints 4, arms 4, laser holder 2 = 10",
    "M2.5 x 8": "Pi 4, FE-URT-1 4 = 8",
    "M2 x 6": "camera 4 (mount G, + M2 nuts 4)",
    "horn screws": "servo accessory screws, unchanged (Pan 4, Tilt 2)",
}

ORIENT = {"lower_deck": [], "top_deck": [((1, 0, 0), 180)], "pan_cage": [], "driver_frame": [],
          "turntable": [((1, 0, 0), 180)], "arm_servo": gp.ORIENT["arm_servo"], "arm_idle": gp.ORIENT["arm_idle"],
          "tilt_cradle": gp.ORIENT["tilt_cradle"], "laser_holder": []}
PRINTED_B = {
    "top_deck": ("P01", "top_deck", "상판 (v0.9.2 + 드라이버 받침틀 나사 구멍 2, 배선 구멍, 플러그 통과 홈)", "BASE", "윗면이 바닥(뒤집어서)", "충전 25 %, 벽 3", 2),
    "lower_deck": ("P02", "lower_deck", "하판 + 기둥 (ㄴ자: -Y쪽 날개 88 × 76에 STM32 받침 3)", "BASE", "하판 바닥이 바닥, 기둥 세워서", "충전 25 %, 벽 4", 2),
}
PRINTED = [  # part no, name, Korean, group, orientation, settings, order
    ("P01", "top_deck", "상판 (v0.9.2 + 밑면 STM32 받침 3, 드라이버 받침틀 나사 구멍 2, 배선 구멍, 플러그 통과 홈)", "BASE", "윗면이 바닥(뒤집어서), 받침이 위로", "충전 25 %, 벽 3", 2),
    ("P02", "lower_deck", "하판 + 기둥 (기둥 55 → 75 mm)", "BASE", "하판 바닥이 바닥, 기둥 세워서", "충전 25 %, 벽 4", 2),
    ("P04", "driver_frame", "FE-URT-1 받침틀", "BASE", "그대로", "충전 40 %, 벽 3", 1),
    ("P05", "pan_cage", "Pan 서보 케이지 (귀 7 mm)", "BASE", "바닥이 바닥", "충전 40 %, 벽 3", 3),
    ("P08", "turntable", "턴테이블 (혼 고리 위 틈 5 mm)", "PAN", "윗면이 바닥(뒤집어서)", "충전 60 %, 벽 4, 서포트: 모든 곳(트리)", 3),
    ("P09", "arm_servo", "서보쪽 팔 (선 통과 창 + 받침판 뒤 홈)", "PAN", "발이 바닥(세워서), 브림", "충전 60 %, 벽 4", 4),
    ("P10", "arm_idle", "부싱쪽 팔", "PAN", "바깥면이 바닥(눕혀서)", "충전 60 %, 벽 4", 4),
    ("P11", "tilt_cradle", "Tilt 크래들 (카메라 E + 레이저 지붕판)", "TILT", "위쪽 끝(지붕판)이 바닥(뒤집어서)", "충전 60 %, 벽 4", 4),
    ("P12", "laser_holder", "레이저 받침 (HW-493)", "TILT", "바닥판이 바닥", "충전 60 %, 벽 4", 4),
]


if MODE == "L":
    PRINTED = [PRINTED_B.get(r[1], r) for r in PRINTED]


def export(P, res):
    if os.path.exists(PKG):
        shutil.rmtree(PKG)
    d_cat, d_prt, d_doc = (os.path.join(PKG, s) for s in ("01_CATIA", "02_PRINT", "03_DOCS"))
    for d in (os.path.join(d_cat, "parts"), os.path.join(d_cat, "reference"), d_prt, d_doc):
        os.makedirs(d)
    groups = {k: cq.Assembly(name=k) for k in ("BASE", "PAN", "TILT")}
    report = []
    for n, (sh, printed, grp) in P.items():
        sub = "parts" if printed else "reference"
        f = os.path.join(d_cat, sub, f"{n}.step")
        cq.exporters.export(sh, f)
        back = cq.importers.importStep(f)
        ok = back.val().isValid() and abs(back.val().Volume() - sh.val().Volume()) < 1e-3 * sh.val().Volume() + 1e-3
        report.append({"file": f"01_CATIA/{sub}/{n}.step", "valid": bool(ok)})
        groups[grp.upper()].add(sh, name=n)
    groups["PAN"].add(groups["TILT"], name="TILT")
    root = cq.Assembly(name=f"gimbal_{VER}")
    root.add(groups["BASE"], name="BASE")
    root.add(groups["PAN"], name="PAN")
    root.export(os.path.join(d_cat, f"gimbal_{VER}_assembly.step"))
    tmp = tempfile.mkdtemp()
    with open(os.path.join(d_prt, "print_list.csv"), "w", newline="", encoding="utf-8-sig") as fh:
        w = csv.writer(fh)
        w.writerow(["순서", "부품번호", "파일", "부품", "출력 방향(파일에 이미 적용)", "설정", "크기 x×y×z [mm]"])
        for pn, src, ko, grp, ori, sett, order in sorted(PRINTED, key=lambda r: (r[6], r[0])):
            s = P[src][0]
            for ax, ang in ORIENT[src]:
                s = s.rotate((0, 0, 0), ax, ang)
            p = os.path.join(tmp, src + ".stl")
            cq.exporters.export(s, p, tolerance=0.02, angularTolerance=0.05)
            m = trimesh.load(p)
            lo, hi = m.bounds
            m.apply_translation([-(lo[0] + hi[0]) / 2, -(lo[1] + hi[1]) / 2, -lo[2]])
            name = f"{pn}_{src}.stl"
            m.export(os.path.join(d_prt, name))
            size = [round(float(v), 1) for v in m.bounds[1] - m.bounds[0]]
            fits = all(a <= b for a, b in zip(size, BED))
            w.writerow([order, pn, name, ko, ori, sett, " × ".join(map(str, size))])
            report.append({"file": f"02_PRINT/{name}", "watertight": bool(m.is_watertight), "fits_bed": fits, "size_mm": size})
    json.dump(res, open(os.path.join(d_doc, "checks_v092s.json"), "w"), indent=1, ensure_ascii=False)
    json.dump(report, open(os.path.join(d_doc, "package_check.json"), "w"), indent=1, ensure_ascii=False)
    with open(os.path.join(d_doc, "BOM.csv"), "w", newline="", encoding="utf-8-sig") as fh:
        w = csv.writer(fh)
        w.writerow(["품목", "규격", "수량", "쓰임"])
        for row in [
            ("서보", "Feetech STS3215", 2, "Pan ID 1, Tilt ID 2 (혼·동봉 혼 나사)"),
            ("서보 드라이버", "Feetech FE-URT-1", 1, "상판 위 받침틀"),
            ("제어 보드", "NUCLEO-F401RE", 1, "상판 밑면에 거꾸로 (Pi 바로 위)" if MODE == "top" else "하판 ㄴ자 날개 위"),
            ("나사", "M3 × 12", 15, "케이지 4, 상판-기둥 4, 팔 4, Nucleo 3"),
            ("너트", "M3", 10, "상판-기둥 4, 팔 4, 레이저 받침 2"),
            ("나사", "M3 × 8", 4, "드라이버 받침틀 → 상판 2, 레이저 받침 → 크래들 2"),
            ("레이저", "HW-493 (650 nm)", 1, "카메라 위 레이저 받침, 케이블 타이 2개"),
            ("나사", "M2.5 × 8", 8, "Pi 4, FE-URT-1 4"),
            ("나사", "M2 × 6", 4, "카메라 → 크래들 (보드 구멍 4개)"),
            ("너트", "M2", 4, "크래들 판 뒤 육각 홈"),
            ("케이블 타이", "폭 4.8 이하", 1, "Tilt 서보 (받침판 아래 선도 같이 묶임)"),
            ("서보 케이블", "5264-3P (서보 동봉)", 2, f"드라이버→Pan 약 {res['cable_mm']['driver->Pan servo bus']} mm, Pan→Tilt 약 {res['cable_mm']['Pan->Tilt servo bus']} mm"),
            ("카메라 케이블", "300 mm (예산 250)", 1, f"경로 약 {res['cable_mm']['camera FPC']} mm"),
            ("점퍼선", "암-암 / 암-수", "6~8", "STM32 ↔ Pi UART, STM32 ↔ FE-URT-1 UART, GND"),
        ]:
            w.writerow(row)
    shutil.copy(os.path.join(HERE, "docs", DOC), os.path.join(PKG, "README_먼저읽기.md"))
    img = os.environ.get("V092S_IMG")      # renders (made outside this script) copied in when given
    if img and os.path.isdir(img):
        os.makedirs(os.path.join(d_doc, "img"))
        for f in sorted(os.listdir(img)):
            if f.startswith("sa_") and f.endswith(".png"):
                shutil.copy(os.path.join(img, f), os.path.join(d_doc, "img", f))
    bad = [r for r in report if not all(v for k, v in r.items() if isinstance(v, bool))]
    zp = shutil.make_archive(PKG, "zip", HERE, os.path.basename(PKG))
    print(f"{len(report)} files checked, problems: {bad if bad else 'none'}")
    return zp


if __name__ == "__main__":
    P, K = build()
    for n, (sh, _, _) in P.items():
        assert sh.val().isValid(), n
    res = checks(P, K)
    for k, v in res.items():
        print(k, v)
    if os.path.exists(os.path.join(HERE, "docs", DOC)):
        print(export(P, res))
