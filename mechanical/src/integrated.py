"""Integrated Stage 1 + Stage 2, v1.0-I (user, 11-26).

Idea: everything that does not need stabilising moves down into a fixed base housing; the 3-RRS platform carries
only the pan/tilt gimbal (the Stage 1 parts already printed: turntable, pan cage, arms, tilt cradle) and the BNO055.

  * Base housing H01 (204 x 210 x 49) under the lid H02 (the old S06 base plate, now a rounded rectangle without
    feet). Inside: Pi 5 + AI HAT+ hung upside down from a tray H03 right under the lid (keeps the camera FPC inside
    300 mm), Nucleo on the floor front-left, FE-URT-1 servo driver on the floor rear-right.
  * Holes: Pi USB-C power cable + servo adapter cable in the rear wall, STM32 USB in the left wall. Vents: floor slots
    under the Pi, slots in the front and rear walls; the lid's crank slots and centre hole let warm air out.
  * Platform P01: Stage 2 platform without the plan B decks; the plate (5 mm, same as the Stage 1 top deck) takes
    the pan servo directly: servo opening, cage pilot holes, camera FPC slot. The gimbal is turned -90 deg so the
    pan cage hangs between legs 210 and 330. BNO055 sits on the 90 deg arm (top face, out of the turntable sweep),
    two slots + nut rails in a 2.2 web.
  * One cable spine: FPC, Pan/Tilt servo bus, IMU I2C and laser wires leave the platform near its centre and drop
    through the lid's centre hole (r12) into the housing.
  * Handles H04 bolt to the housing side walls (horizontal M3 x 8, tongue 2.2 + wall 2.2).
  * Fasteners: every new joint is two ears + M3 x 8 + nut (tray: side-entry nut slots in 45 deg corbels; lid v2.0b: open notch ledges, nut from outside).
    Kept from Stage 1: cage -> plate M3 self-tap (the printed cage), Pi -> HAT standoffs M2.5 x 8.
Stage 2 kinematics (RB, HS, A, L, RP, T_OFF) and the rods, cranks, sleeves, rings are unchanged (v0.6).

v1.1-I (user, 11-26): the servo driver feeds every servo directly, so it moves to the centre: on the floor right under
  the Pi (the Pi has to stay at the top centre for the camera FPC). The housing is 18 mm deeper (49 -> 67) so the
  driver clears the AI HAT by 8 mm. Longest driver -> servo run 171 -> 105 mm (all three legs equal), driver -> spine
  130 -> 49 mm. Floor vents move around the driver; the adapter-cable hole moves to the rear centre.

v1.2-I (user, 11-26): the driver hangs upside down from the tray right under the lid centre (servo cables come
  straight in through the lid), the Pi moves below it - still upside down, hung from the tray on long bosses that pass
  beside the driver, so its camera port stays high (FPC margin ~35 mm; a Pi lying on the floor would leave ~10 mm).
  Housing 67 -> 63 mm. BNO055 slots longer (hole spacing 13..25 mm) so the fit can be adjusted at assembly.

v1.3-I (user, 11-28): takes Stage 2 v0.7 - rod eye d15 + fan, rod body 1.2 mm clear of the crank; crank front face
  plain (no D recess), sleeve without key. Nothing else changes.

v1.4-I (user, 11-28): takes Stage 2 v0.8. The IMU is a BNO085 on a GY-BNO08X board (25 x 16; mounting holes along one
  long edge, pin header along the other). The board now lies tangentially on the 90 deg arm: header edge inward over a
  27 x 6 window through the plate (pins point down, plugs connect under the platform), mounting slots on the outer
  edge (hole spacing 13..25 mm, adjust at assembly). Board inner edge r 32.5, outside the turntable sweep (r 30 up to
  10 mm above the plate). Arm widened to +-17 mm around the sensor. The old r3.5 wire hole is gone.
"""
import csv
import json
import math
import os
import shutil
import sys

import cadquery as cq
import numpy as np
import trimesh

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import stage2 as S                      # noqa: E402
from stage2 import G, g, kin, box, cyl_z, to_leg  # noqa: E402

VER = "i14"
PKG = os.path.join(os.path.dirname(HERE), "release", "integrated")   # integrated_v20.py builds the current version into it

# ----------------------------------------------------------------------------- housing
HX, HY = 82.0, 82.0                     # v2.0 (user, 12-02): 204 x 210 did not fit the printer -> 164 x 164
H_TOP = -S.BASE_T                       # housing rim = lid underside (-6)
H_FLOOR_T, H_WALL = 3.0, 3.0
H_FLOOR_TOP = -82.0                     # v2.0: deeper (the Nucleo stands on the front wall, 70 mm tall)
H_BOT = H_FLOOR_TOP - H_FLOOR_T         # -55
H_R = 14.0                              # corner radius
IX, IY = HX - H_WALL, HY - H_WALL       # inner half sizes

# corbels carrying the lid (z top = rim) and the tray: (x, y on the inner wall face, inward normal)
LID_CORBELS = [(-50.0, IY, 0, -1), (50.0, IY, 0, -1), (-55.0, -IY, 0, 1),   # v2.0: clear of the Nucleo (front wall
               (IX, 40.0, -1, 0), (-IX, 40.0, 1, 0), (-IX, -45.0, 1, 0)]          # x -7..76) and its USB hole (right)
TRAY_T, TRAY_EAR_T = 3.0, S.EAR_T
TRAY_TOP = H_TOP - 3.5                  # M2.5 heads on the tray top stay under the lid
TRAY_Z = (TRAY_TOP - TRAY_T, TRAY_TOP)
TRAY_HW = 30.0
TRAY_CORBELS = [(IX, 0.0, -1, 0), (-IX, 0.0, 1, 0)]
CORBEL_HW, CORBEL_D, CORBEL_H = 6.0, 10.0, 12.0
BOLT_IN = 5.0                           # bolt axis from the wall face (tray corbels)
# v2.0b (user, 12-03): lid joints open to the outside - no buried nut. A notch in the outer wall under the rim leaves
# a 2.2 ledge (housing ear) under the lid; the nut goes on from outside, a flat against the notch back face stops it
# turning. Footprint stays 164 x 164.
LUG_ND, LUG_NW, LUG_NH = 8.6, 16.0, 13.0     # notch depth from the outer face, width, height under the ledge
LUG_SIDE = 2.5                               # notch side / back wall
NUT_AF = 5.5
LUG_A = LUG_ND - NUT_AF / 2 - 0.2            # bolt axis from the outer face (5.65)

# ----------------------------------------------------------------------------- Pi 5 (upside down under the tray)
PI_L, PI_W = g.PI_L, g.PI_W
PI_BOSS_R = 3.8
PI_BACK_Z = TRAY_Z[0] - 3.0 - 11.5 - 3.0   # v1.2: under the hung driver (standoff 3 + driver 11.5 + gap 3)


def pi_h(lx, ly, lz=0.0):
    """Pi local (x along 85 PCIe->USB, y along 56 from the port edge, z up from the PCB back face) -> housing.
    Upside down (180 deg about x): port edge at y = +28 facing the rear wall, camera connector next to the centre."""
    return lx - PI_L / 2, PI_W / 2 - ly, PI_BACK_Z - lz


def pi_box(lx0, lx1, ly0, ly1, lz0, lz1):
    a, b = pi_h(lx0, ly0, lz0), pi_h(lx1, ly1, lz1)
    return box(min(a[0], b[0]), max(a[0], b[0]), min(a[1], b[1]), max(a[1], b[1]), min(a[2], b[2]), max(a[2], b[2]))


def pi_model():
    pcb = pi_box(0, PI_L, 0, PI_W, 0, g.PI_PCB)
    stack = pi_box(2, PI_L - 20, 2, PI_W - 2, g.PI_PCB, g.PI_STACK_H)
    usb = pi_box(PI_L - 20, PI_L + 3, 1, PI_W - 1, g.PI_PCB, g.PI_PCB + 16)
    usbc = pi_box(g.PI_PORTS["USB-C"] - 4.5, g.PI_PORTS["USB-C"] + 4.5, -1.0, 7.0, g.PI_PCB, g.PI_PCB + 3.3)
    m = pcb.union(stack).union(usb).union(usbc)
    for lx, ly in g.PI_HOLES:
        x, y, _ = pi_h(lx, ly)
        m = m.cut(cyl_z(1.35, PI_BACK_Z - 5, PI_BACK_Z + 1, x, y))
    return m


PI_CAM = pi_h(48.0, 4.0, g.PI_PCB + 1.0)                       # CAM/DISP connector [VERIFY]
PI_USBC = pi_h(g.PI_PORTS["USB-C"], 0.0, g.PI_PCB + 1.65)

# ----------------------------------------------------------------------------- Nucleo (v2.0: standing on the front wall)
# board coordinates (xb across 70, yb along 82.5, zb up from the PCB centre) -> housing: x = NX0 + yb (USB end to the
# right wall), z = NZ0 + xb (board vertical), y = NYB + zb (components face inward, pins on the back toward the wall)
NUC_SO = 11.0                           # wall -> PCB back (bottom pins reach 8.8)
NUC_X0 = IX - 2.0 - 81.5                # USB end 2 mm from the right wall
NUC_Z0 = H_FLOOR_TOP + 4.0 + 43.89      # board bottom edge 4 mm over the floor (top edge at z -8, lid underside -6)
NUC_YB = -IY + NUC_SO + 0.75


def nuc_p(xb, yb, zb=0.0):
    return NUC_X0 + yb, NUC_YB + zb, NUC_Z0 + xb


def nuc_box(x0, x1, y0, y1, z0, z1):
    a, b = nuc_p(x0, y0, z0), nuc_p(x1, y1, z1)
    return box(min(a[0], b[0]), max(a[0], b[0]), min(a[1], b[1]), max(a[1], b[1]), min(a[2], b[2]), max(a[2], b[2]))


def nucleo_model():
    from gimbal_v092s import NUC_PCB, NUC_BLOCKS, NUC_HOLES
    m = nuc_box(*NUC_PCB, -0.75, 0.75)
    for bb in NUC_BLOCKS:
        m = m.union(nuc_box(*bb))
    m = m.union(nuc_box(-20.15, 2.37, 47.8, 53.8, 11.49, 24.0))     # jumper plugs on the Arduino headers (keep-out)
    for hx, hy in NUC_HOLES:
        x, y, z = nuc_p(hx, hy)
        m = m.cut(S.cyl_y(1.6, y - 20, y + 20, x, z))
    return m


NUC_USB = nuc_p(3.2, 81.5, 2.75)

# ----------------------------------------------------------------------------- servo driver (floor, rear-right)
DRV_C = (0.0, 0.0)                      # v1.2: centre, hung upside down under the tray (right under the lid)
DRV_SO = 3.0
DRV_Z0 = TRAY_Z[0] - DRV_SO               # PCB back face (towards the tray); components hang below
DRV_HOLES = [(DRV_C[0] + sx * 24.4, DRV_C[1] + sy * 14.4) for sx in (-1, 1) for sy in (-1, 1)]


def driver_model():
    from gimbal_v092s import DRV_L, DRV_W, DRV_H
    x, y = DRV_C
    m = box(x - DRV_L / 2, x + DRV_L / 2, y - DRV_W / 2, y + DRV_W / 2, DRV_Z0 - 1.6, DRV_Z0)
    m = m.union(box(x - DRV_L / 2, x + DRV_L / 2, y - DRV_W / 2 + 7, y + DRV_W / 2 - 7, DRV_Z0 - DRV_H + 1.5, DRV_Z0 - 1.6))
    for hx, hy in DRV_HOLES:
        m = m.cut(cyl_z(1.5, DRV_Z0 - 3, DRV_Z0 + 1, hx, hy))
    return m


# ----------------------------------------------------------------------------- holes in the walls
REAR_USBC = (PI_USBC[0], PI_USBC[2], 15.0, 10.0)        # x, z, w, h  (plug overmould passes)
REAR_DC = (20.0, -24.0, 12.0)                           # x, z, d     (adapter cable, level with the hung driver)
RIGHT_USB = (NUC_USB[1], NUC_USB[2], 13.0, 10.0)        # v2.0: y, z, w, h  (mini USB plug, right wall)
HANDLE_BOLTS = [(sy * 15.0, -16.0) for sy in (-1, 1)]   # (y, z) on the side walls


def hull_outline(z0, z1, hx=HX, hy=HY, r=H_R):
    return box(-hx, hx, -hy, hy, z0, z1).edges("|Z").fillet(r)


def corbel(px, py, nx, ny, z_top):
    """Block on the inner wall face: top 2.2 above a side-entry nut slot, 45 deg chamfer underneath."""
    tx, ty = -ny, nx
    def P(a, b):  # (inward, tangential) -> xy
        return px + nx * a + tx * b, py + ny * a + ty * b
    hw, d, h = CORBEL_HW, CORBEL_D, CORBEL_H
    # profile in the (inward, z) plane, extruded along the tangent
    prof = [(-H_WALL + 0.01, z_top), (d, z_top), (d, z_top - h), (-H_WALL + 0.01, z_top - h - d - H_WALL)]
    wp = cq.Workplane("XZ").polyline(prof).close().extrude(-2 * hw).translate((0, -hw, 0))
    ang = math.degrees(math.atan2(ny, nx))
    blk = wp.rotate((0, 0, 0), (0, 0, 1), ang).translate((px, py, 0))
    bx, by = P(BOLT_IN, 0)
    zs1 = z_top - S.EAR_T
    zs0 = zs1 - g.NUT_POCKET_H
    af = g.NUT_POCKET_AF
    slot = g.hex_z(af, zs0, zs1, 0, 0, rot=0).union(box(0, d + 1, -af / 2, af / 2, zs0, zs1))
    slot = slot.rotate((0, 0, 0), (0, 0, 1), ang).translate((bx, by, 0))
    blk = blk.cut(slot).cut(cyl_z(1.7, z_top - h + 1.0, z_top + 1, bx, by))
    return blk, (bx, by)


def lug(px, py, nx, ny):
    """v2.0b lid joint: (block to add inside the wall, notch to cut from outside, bolt xy)."""
    ang = math.degrees(math.atan2(ny, nx))
    ztop = H_TOP
    zb = ztop - S.EAR_T - LUG_NH
    back = LUG_ND - H_WALL + LUG_SIDE            # block depth past the inner face
    hw = LUG_NW / 2 + LUG_SIDE
    prof = [(-H_WALL + 0.01, ztop), (back, ztop), (back, zb), (-H_WALL + 0.01, zb - back - H_WALL)]
    blk = cq.Workplane("XZ").polyline(prof).close().extrude(-2 * hw).translate((0, -hw, 0))
    notch = box(-H_WALL - 1.0, LUG_ND - H_WALL, -LUG_NW / 2, LUG_NW / 2, zb, ztop - S.EAR_T)
    notch = notch.edges("|X and >Z").fillet(1.5)
    xb = LUG_A - H_WALL
    hole = cyl_z(1.7, zb - 1, ztop + 1, xb, 0)
    def place(o):
        return o.rotate((0, 0, 0), (0, 0, 1), ang).translate((px, py, 0))
    return place(blk), place(notch.union(hole)), (px + nx * xb, py + ny * xb)


def housing():
    h = hull_outline(H_BOT, H_TOP).cut(hull_outline(H_FLOOR_TOP, H_TOP + 1, IX, IY, H_R - H_WALL))
    for px, py, nx, ny in LID_CORBELS:
        h = h.union(lug(px, py, nx, ny)[0])
    for px, py, nx, ny in TRAY_CORBELS:
        h = h.union(corbel(px, py, nx, ny, TRAY_Z[1] - TRAY_EAR_T)[0])
    # v2.0 Nucleo standoffs: horizontal bosses on the front wall (M3 self-tap like Stage 1), each with a 45 deg
    # gusset underneath so it prints without support
    from gimbal_v092s import NUC_HOLES
    for hx, hy in NUC_HOLES:
        x, y, z = nuc_p(hx, hy)
        y_end = NUC_YB - 0.75
        h = h.union(S.cyl_y(3.5, -IY - 0.01, y_end, x, z))
        L = y_end + IY
        gus = (cq.Workplane("YZ").polyline([(-IY - 0.01, z), (y_end, z), (-IY - 0.01, z - L)]).close()
               .extrude(4.0).translate((x - 2.0, 0, 0)))
        h = h.union(gus)
        h = h.cut(S.cyl_y(g.PILOT_R, -HY + 1.0, y_end + 1, x, z))
    # rear wall: Pi USB-C cable, adapter cable
    x, z, w, hh = REAR_USBC
    h = h.cut(box(x - w / 2, x + w / 2, IY - 1, HY + 1, z - hh / 2, z + hh / 2).edges("|Y").fillet(2.5))
    x, z, d = REAR_DC
    h = h.cut(S.cyl_y(d / 2, IY - 1, HY + 1, x, z))
    # right wall: STM32 USB (v2.0)
    y, z, w, hh = RIGHT_USB
    h = h.cut(box(IX - 1, HX + 1, y - w / 2, y + w / 2, z - hh / 2, z + hh / 2).edges("|X").fillet(2.5))
    # vents: floor slots under the Pi, rows in the front and rear walls
    for k in range(9):          # v1.2: under the Pi again
        xv = -36.0 + 9.0 * k
        h = h.cut(box(xv - 1.6, xv + 1.6, -20.0, 20.0, H_BOT - 1, H_FLOOR_TOP + 1).edges("|Z").fillet(1.55))
    for k in range(10):
        xv = -45.0 + 10.0 * k
        if abs(xv) > IX - 12:
            continue
        if abs(xv - REAR_USBC[0]) < 12 or abs(xv - REAR_DC[0]) < 10:
            continue
        if any(ny < 0 and abs(xv - px) < LUG_NW / 2 + LUG_SIDE + 3 for px, py, nx, ny in LID_CORBELS):
            continue
        h = h.cut(box(xv - 1.6, xv + 1.6, IY - 1, HY + 1, H_TOP - 24.0, H_TOP - 8.0).edges("|Y").fillet(1.55))
    for k in range(5):          # v2.0: front vents left of the Nucleo
        xv = -65.0 + 10.0 * k
        h = h.cut(box(xv - 1.6, xv + 1.6, -HY - 1, -IY + 1, H_FLOOR_TOP + 4.0, H_FLOOR_TOP + 30.0).edges("|Y").fillet(1.55))
    # handle joints: wall thinned to 2.2 from inside + nut wall on the inner face
    for s in (-1, 1):
        for y, z in HANDLE_BOLTS:
            xi = s * IX
            h = h.cut(S.g.cyl_x(4.6, *sorted((xi, xi - s * (H_WALL - S.EAR_T))), z, y))
            xi2 = s * (HX - S.EAR_T)
            af = g.NUT_POCKET_AF
            ring = (cq.Workplane("YZ").polygon(6, (af + 2.4) / math.cos(math.pi / 6)).extrude(S.CRADLE_H)
                    .cut(cq.Workplane("YZ").polygon(6, af / math.cos(math.pi / 6)).extrude(S.CRADLE_H)))
            x0 = xi2 - S.CRADLE_H if s > 0 else xi2
            h = h.union(ring.translate((x0, y, z)))
            h = h.cut(S.g.cyl_x(1.7, *sorted((s * (HX + 1), s * (IX - 3))), z, y))
    for px, py, nx, ny in LID_CORBELS:
        h = h.cut(lug(px, py, nx, ny)[1])
    return h


def lid():
    """H02: the Stage 2 base plate as the housing lid (rounded rectangle, no feet, no plate handle ears)."""
    b = hull_outline(-S.BASE_T, 0)
    for i in range(3):
        b = b.union(to_leg(S.cradle_leg(), i))
        b = b.cut(to_leg(box(48.0, 80.0, 1.0, 21.0, -S.BASE_T - 1, 0.5).edges("|Z").fillet(4.0), i))
        y0 = -g.SV_H - S.SV_CLR
        b = b.cut(to_leg(cyl_z(5.5, -S.BASE_T - 1, 1, G.RB, y0 - S.WALL - 7.0), i))   # servo cable down
    b = b.cut(cyl_z(12.0, -S.BASE_T - 1, 1))                                       # cable spine
    cx = PI_CAM[0]                                                                 # v1.2: FPC slot straight over the
    b = b.cut(box(cx - 8.5, cx + 8.5, 0.0, FPC_LID_Y, -S.BASE_T - 1, 1).edges("|Z").fillet(3.0))   # camera port (clear of the 90 deg cradle)
    for px, py, nx, ny in LID_CORBELS:
        bx, by = lug(px, py, nx, ny)[2]
        b = b.cut(cyl_z(1.7, -S.BASE_T - 1, 1, bx, by)).cut(cyl_z(3.3, -S.BASE_T + S.EAR_T, 1, bx, by))
    return b


def tray():
    """H03: beam wall to wall under the lid; the Pi stack hangs under it (bosses down when fitted)."""
    t = box(-IX + 0.3, IX - 0.3, -TRAY_HW, TRAY_HW, *TRAY_Z).edges("|Z").fillet(4.0)
    for s in (-1, 1):   # ends thinned to EAR_T over the corbels
        t = t.cut(box(*sorted((s * (IX - 0.3) - s * (CORBEL_D + 1.0), s * (IX + 1))), -TRAY_HW - 1, TRAY_HW + 1,
                      TRAY_Z[0] - 1, TRAY_Z[1] - TRAY_EAR_T))
    for lx, ly in g.PI_HOLES:
        x, y, _ = pi_h(lx, ly)
        t = t.union(cyl_z(PI_BOSS_R, PI_BACK_Z, TRAY_Z[0] + 0.01, x, y))
        t = t.cut(cyl_z(1.4, PI_BACK_Z - 1, TRAY_Z[1] + 1, x, y))
        t = t.cut(cyl_z(2.6, PI_BACK_Z + 1.5, TRAY_Z[1] + 1, x, y))          # head seat: M2.5 x 8 reaches the HAT standoff
    for x, y in DRV_HOLES:     # v1.2: driver hangs on 4 short bosses (M3 self-tap from below, like Stage 1)
        t = t.union(cyl_z(3.2, DRV_Z0, TRAY_Z[0] + 0.01, x, y))
        t = t.cut(cyl_z(g.PILOT_R, DRV_Z0 - 1, TRAY_Z[1] - 1.0, x, y))
    t = t.cut(cyl_z(12.0, TRAY_Z[0] - 1, TRAY_Z[1] + 1))                    # cable spine
    t = t.cut(box(-8.0, 8.0, -TRAY_HW - 1, 0, TRAY_Z[0] - 1, TRAY_Z[1] + 1))  # spine -> front (IMU, laser to the Nucleo side)
    cx, cy, _ = PI_CAM
    t = t.cut(box(cx - 7.5, cx + 7.5, cy - 8.0, TRAY_HW + 1, TRAY_Z[0] - 1, TRAY_Z[1] + 1))   # FPC to the camera port
    for px, py, nx, ny in TRAY_CORBELS:
        bx, by = corbel(px, py, nx, ny, TRAY_Z[1] - TRAY_EAR_T)[1]
        t = t.cut(cyl_z(1.7, TRAY_Z[0] - 1, TRAY_Z[1] + 1, bx, by))
    return t


def handle(s):
    """H04: grip loop + vertical tongue 2.2 on the side wall (bolts horizontal). Prints grip down, tongue up."""
    x0 = s * HX
    xa, xb = sorted((x0, x0 + s * S.EAR_T))
    tongue = box(xa, xb, -22.0, 22.0, -26.0, -9.0).edges("|X").fillet(3.0)
    g0, g1 = sorted((x0 + s * S.EAR_T - s * 0.01, x0 + s * 46.0))
    grip = box(g0, g1, -28.0, 28.0, -26.0, -16.0).edges("|Z").fillet(8.0)
    w0, w1 = sorted((x0 + s * 10.0, x0 + s * 36.0))
    grip = grip.cut(box(w0, w1, -22.0, 22.0, -27.0, -15.0).edges("|Z").fillet(6.0))
    hdl = tongue.union(grip)
    for y, z in HANDLE_BOLTS:
        hdl = hdl.cut(S.g.cyl_x(1.7, xa - 1, xb + 1, z, y))
    return hdl


# ----------------------------------------------------------------------------- platform + gimbal
GIMBAL_ROT = -90.0                      # gimbal x (pan cage long axis) -> platform -y: cage hangs between legs
GIMBAL_PARTS = ["turntable", "pan_cage", "arm_servo", "arm_idle", "tilt_cradle"]
GIMBAL_REFS = ["pan_servo", "tilt_servo", "camera", "pan_horn", "tilt_horn", "fasteners_pan", "fasteners_tilt", "laser_hw493"]


def gim(shape):
    return shape.rotate((0, 0, 0), (0, 0, 1), GIMBAL_ROT).translate((0, 0, S.PT_Z[1]))


def gxy(x, y):
    a = math.radians(GIMBAL_ROT)
    return x * math.cos(a) - y * math.sin(a), x * math.sin(a) + y * math.cos(a)


IMU_ANG = 100.0                         # along the 90 deg arm (the arm points at the ball, ~100 deg)
IMU_SLOT_X = (6.5, 12.5)                # slots along the board's long side: hole spacing 13..25 mm, adjust at assembly
IMU_R_HOLE = 45.75                      # v1.4: mounting-hole row (outer long edge, 2.75 in from the edge, photo)
IMU_R_HDR = 34.5                        # v1.4: pin-header row (inner long edge, ~2 mm in from the edge, photo)
IMU_WIN = (31.0, 37.0, 13.5)            # v1.4: header window r0, r1, half length (10 pins + plugs pass)
FPC_LID_Y = 17.0                        # v1.2: lid slot reaches y 17 (the 90 deg cradle wall starts at y 19.7)


def imu_frame(shape):
    """v1.4 local IMU frame: x = tangential (board long side), y = radius along IMU_ANG."""
    return shape.rotate((0, 0, 0), (0, 0, 1), IMU_ANG - 90.0)


CABLE_SLOT_DX, CABLE_SLOT_W = 10.0, 26.0


def platform_i():
    """P01: Stage 2 platform, plan B interface removed, pan-deck features added (in the gimbal frame, turned)."""
    p = cyl_z(46.0, *S.PT_Z)
    for i in range(3):
        b = S.ball_local(i)
        a = math.degrees(math.atan2(b[1], b[0]))
        ln = float(np.hypot(b[0], b[1]))
        p = p.union(box(0, ln, -14.0, 14.0, *S.PT_Z).rotate((0, 0, 0), (0, 0, 1), a))
        p = p.union(S.at_ball(cyl_z(S.BOSS_R, 0, S.PT_Z[1]), i)).union(S.at_ball(S.boss_ears(), i))
    for i in range(3):
        p = p.cut(S.at_ball(S.cup_cutter(), i))
    # pan servo opening, cage pilots, FPC + bus riser slot (same as the Stage 1 top deck, axial routing)
    c = 0.4
    cut = box(-g.SV_SHAFT_FROM_END - c, g.SV_L - g.SV_SHAFT_FROM_END + c, -g.SV_W / 2 - c, g.SV_W / 2 + c, -10, 10)
    # v2.0e (user, 12-06): cable passage widened - FPC + Pan/Tilt bus plugs + BNO085 6 wires + laser pass together.
    # 3.8 x 18 -> CABLE_SLOT_DX x CABLE_SLOT_W (grows outward, away from the cage wall; ends rounded)
    xa, xb = -g.AX_RISE_X + 1.0 - CABLE_SLOT_DX, -g.AX_RISE_X + 1.0
    cs = box(xa, xb, -CABLE_SLOT_W / 2, CABLE_SLOT_W / 2, -10, 10).edges("|Z").fillet(3.0)
    cut = cut.union(cs)
    for sx, sy in g.CAGE_BOLTS:
        cut = cut.union(cyl_z(g.PILOT_R, -10, 10, sx, sy))
    p = p.cut(gim(cut.translate((0, 0, -5))))
    # v1.4 BNO085 (GY-BNO08X), board tangential: widened pad, slots + nut rails in a 2.2 web on the outer edge,
    # header window through the plate on the inner edge
    p = p.union(imu_frame(box(-17.0, 17.0, 28.0, 51.0, *S.PT_Z)))
    web0 = S.PT_Z[1] - S.EAR_T
    rh = IMU_R_HOLE
    pocket = box(-15.5, 15.5, rh - 4.0, rh + 4.0, S.PT_Z[0] - 1, web0)
    af = g.M25_POCKET_AF
    rails = None
    slots = None
    for sx in (-1, 1):
        xa, xb = sorted((sx * IMU_SLOT_X[0], sx * IMU_SLOT_X[1]))
        for sy in (-1, 1):
            y0 = rh + sy * af / 2
            r = box(xa - 1.5, xb + 1.5, *sorted((y0, y0 + sy * 1.2)), web0 - S.CRADLE_H, web0 + 0.01)
            rails = r if rails is None else rails.union(r)
        sl = box(xa, xb, rh - S.SLOT_W / 2, rh + S.SLOT_W / 2, S.PT_Z[0] - 1, S.PT_Z[1] + 1)
        sl = sl.union(cyl_z(S.SLOT_W / 2, S.PT_Z[0] - 1, S.PT_Z[1] + 1, xa, rh)).union(cyl_z(S.SLOT_W / 2, S.PT_Z[0] - 1, S.PT_Z[1] + 1, xb, rh))
        slots = sl if slots is None else slots.union(sl)
    r0, r1, hl = IMU_WIN
    win = box(-hl, hl, r0, r1, S.PT_Z[0] - 1, S.PT_Z[1] + 1).edges("|Z").fillet(2.0)
    p = p.cut(imu_frame(pocket)).union(imu_frame(rails)).cut(imu_frame(slots)).cut(imu_frame(win))
    return p


def bno_on_platform():
    """GY-BNO08X: board on the plate, parts up; header pins down through the window, plugs under the platform."""
    bx = S.BOARD[0] / 2
    y0 = IMU_R_HDR - 2.0                                   # board inner edge r 32.5
    z = S.PT_Z[1]
    m = box(-bx, bx, y0, y0 + S.BOARD[1], z, z + 1.6).union(box(-5, 5, y0 + 5, y0 + 12, z + 1.6, z + 4.1))
    m = m.union(box(-12.2, 12.2, IMU_R_HDR - 1.2, IMU_R_HDR + 1.2, S.PT_Z[0] - 3.5, z))              # pins
    m = m.union(box(-12.7, 12.7, IMU_R_HDR - 1.3, IMU_R_HDR + 1.3, S.PT_Z[0] - 11.0, S.PT_Z[0] - 3.5))  # plugs
    return imu_frame(m)


def planb(name):
    return S.planb_shape(name)


# ----------------------------------------------------------------------------- assembly
def parts_local():
    P = {}
    P["housing"] = (housing(), True, "base")
    P["lid"] = (lid(), True, "base")
    P["tray"] = (tray(), True, "base")
    for k, s in enumerate((-1, 1)):
        P[f"handle_{k + 1}"] = (handle(s), True, "base")
    P["pi5stack"] = (pi_model(), False, "base")
    P["nucleo"] = (nucleo_model(), False, "base")
    P["driver"] = (driver_model(), False, "base")
    for i in range(3):
        P[f"strap_{i + 1}"] = (to_leg(S.bar_leg(), i), True, "base")
        P[f"servo_{i + 3}"] = (to_leg(S.servo_leg(), i), False, "base")
        P[f"crank_{i + 1}"] = (S.crank_leg0(), True, f"crank{i}")
        P[f"horn_{i + 3}"] = (S.horn_leg(), False, f"crank{i}")
        P[f"pin_{i + 1}"] = (S.pin_leg0(), False, f"crank{i}")
        P[f"cap_{i + 1}"] = (S.cap_leg0(), True, f"crank{i}")
        P[f"rod_{i + 1}"] = (S.rod_local(), True, f"rod{i}")
        P[f"ring_{i + 1}"] = (S.at_ball(S.ring_local(), i), True, "platform")
    P["platform"] = (platform_i(), True, "platform")
    P["bno085"] = (bno_on_platform(), False, "platform")
    for n in GIMBAL_PARTS + GIMBAL_REFS:
        P["g_" + n] = (gim(planb(n)), n in GIMBAL_PARTS, "platform")
    return P


EXPECTED = {("servo", "horn"), ("horn", "crank"), ("crank", "pin"), ("pin", "cap"), ("crank", "cap"),
            ("platform", "ring"), ("lid", "servo"), ("lid", "strap"), ("lid", "housing"), ("housing", "handle"),
            ("housing", "tray"), ("tray", "pi5stack"), ("housing", "nucleo"), ("housing", "driver"),
            ("platform", "bno085"), ("platform", "g_pan_cage"), ("platform", "g_pan_servo"),
            ("g_pan_cage", "g_pan_servo")}


def kind(n):
    return n if n.startswith("g_") else n.split("_")[0]


FAILED = []


def checks(P, M):
    """Pairs that move against each other (crank / rod groups vs everything, base vs platform) over the sweep."""
    skip = {n for n in P if n.startswith("g_") and n not in ("g_pan_cage", "g_pan_servo")}
    worst = {}
    poses = [(0.0, 0.0)] + [(t, az) for t in (10.0, 15.0, 20.0) for az in range(0, 360, 30)]
    for tilt, az in poses:
        roll, pitch = math.radians(tilt) * math.cos(math.radians(az)), math.radians(tilt) * math.sin(math.radians(az))
        for dz in ((0.0,) if tilt else (-3.0, 0.0, 3.0)):
            T = S.frames(kin.pose(G, roll, pitch, dz))
            placed = {n: M[n].copy().apply_transform(T[P[n][2]]) for n in P if n not in skip}
            names = list(placed)
            for a in range(len(names)):
                for b in range(a + 1, len(names)):
                    na, nb = names[a], names[b]
                    ga, gb = P[na][2], P[nb][2]
                    if ga == gb:
                        continue
                    if not (ga.startswith(("crank", "rod")) or gb.startswith(("crank", "rod")) or {ga, gb} == {"base", "platform"}):
                        continue
                    A, B = placed[na], placed[nb]
                    if np.any(A.bounds[1] < B.bounds[0]) or np.any(B.bounds[1] < A.bounds[0]):
                        continue
                    try:
                        v = trimesh.boolean.intersection([A, B], engine="manifold").volume
                    except Exception:
                        FAILED.append(f"{na} x {nb}")
                        continue
                    key = f"{na} x {nb}"
                    if v > worst.get(key, (0.0,))[0] + 1e-6:
                        worst[key] = (round(float(v), 3), tilt, az, dz)
    return worst


def static_overlaps(P, M):
    """Base parts against each other (fixed assembly) - only the expected contacts may overlap."""
    base = [n for n in P if P[n][2] == "base"]
    out = {}
    for a in range(len(base)):
        for b in range(a + 1, len(base)):
            A, B = M[base[a]], M[base[b]]
            if np.any(A.bounds[1] < B.bounds[0]) or np.any(B.bounds[1] < A.bounds[0]):
                continue
            v = trimesh.boolean.intersection([A, B], engine="manifold").volume
            if v > 1e-3:
                out[f"{base[a]} x {base[b]}"] = round(float(v), 3)
    return out


def polylen(pts):
    return float(sum(np.linalg.norm(np.subtract(b, a)) for a, b in zip(pts, pts[1:])))


def fpc_route(q):
    """Camera -> riser (Stage 1 axial routing, gimbal frame) -> under the platform -> lid hole -> Pi CAM port."""
    import gimbal_v092s  # noqa: F401  (sets the axial-routing constants on g)
    up = g.cable_routes_axial()["camera FPC"]
    upper = up[:9]                                  # ends at the riser bottom, under the deck
    T = S.frames(q)["platform"]
    a = math.radians(GIMBAL_ROT)
    Rg = np.array([[math.cos(a), -math.sin(a), 0], [math.sin(a), math.cos(a), 0], [0, 0, 1]])
    up_b = [tuple((T @ np.r_[Rg @ np.array(p) + [0, 0, S.PT_Z[1]], 1.0])[:3]) for p in upper]
    rx, ry, rz = up_b[-1]
    cx, cy, cz = PI_CAM
    lower = [(rx, ry, rz - 10.0), (cx, FPC_LID_Y - 3.0, 6.0), (cx, FPC_LID_Y - 3.0, -8.0), (cx, PI_W / 2 + 3.0, cz + 3.0),
             (cx, PI_W / 2 + 3.0, cz - 4.0), (cx, cy, cz - 4.0), PI_CAM]
    return polylen(up_b), up_b + lower


def build_viewer_meshes(P, M):
    out = os.path.join(HERE, "viewer_meshes_i")
    if os.path.exists(out):
        shutil.rmtree(out)
    os.makedirs(out)
    meta = {}
    for n, m in M.items():
        m.export(os.path.join(out, n + ".stl"))
        meta[n] = {"group": P[n][2], "printed": P[n][1]}
    json.dump(meta, open(os.path.join(out, "meta.json"), "w"))


PRINT_NAMES = {"housing": "H01_housing", "lid": "H02_lid", "tray": "H03_pi_tray", "handle_1": "H04_handle",
               "platform": "P01_platform", "crank_1": "S01_crank", "rod_1": "S02_rod", "ring_1": "S03_ring",
               "strap_1": "S04_strap", "cap_1": "S09_pin_sleeve"}
PRINT_QTY = {"housing": 1, "lid": 1, "tray": 1, "handle_1": 2, "platform": 1, "crank_1": 3, "rod_1": 3, "ring_1": 3,
             "strap_1": 3, "cap_1": 3}


def print_orient(n, s):
    if n == "tray":
        return s.rotate((0, 0, 0), (1, 0, 0), 180)       # bosses up
    if n == "platform":
        return s.rotate((0, 0, 0), (1, 0, 0), 180)       # top face on the bed
    if n.startswith("handle"):
        return s                                         # grip on the bed, tongue up
    return S.print_orient(n, s)


def main():
    if os.path.exists(PKG):
        shutil.rmtree(PKG)
    for d in ("01_CATIA/parts", "01_CATIA/reference", "02_PRINT", "03_DOCS"):
        os.makedirs(os.path.join(PKG, d), exist_ok=True)
    P = parts_local()
    q0 = kin.pose(G, 0, 0)
    T0 = S.frames(q0)
    asm = cq.Assembly(name="integrated_v14")
    for n, (s, printed, grp) in P.items():
        placed = S.shape_at(s, T0[grp])
        asm.add(placed, name=n, color=cq.Color(0.85, 0.55, 0.2) if printed else cq.Color(0.6, 0.6, 0.65))
        if not n.startswith("g_"):
            cq.exporters.export(placed, os.path.join(PKG, "01_CATIA", "parts" if printed else "reference", n + ".step"))
    asm.save(os.path.join(PKG, "01_CATIA", "integrated_v14_assembly.step"))
    rows = []
    for n, cnt in PRINT_QTY.items():
        s = P[n][0]
        if n.startswith("ring"):
            s = S.ring_local()
        if n.startswith("strap"):
            s = S.bar_leg()
        s = print_orient(n, s)
        bb = s.val().BoundingBox()
        s = s.translate((-bb.center.x, -bb.center.y, -bb.zmin))
        cq.exporters.export(s, os.path.join(PKG, "02_PRINT", PRINT_NAMES[n] + ".stl"), tolerance=0.03, angularTolerance=0.1)
        sz = S.bed_fit(s)
        rows.append([PRINT_NAMES[n], cnt, sz, all(a <= b for a, b in zip(sz, S.BED)), round(s.val().Volume() / 1000, 1)])
    with open(os.path.join(PKG, "02_PRINT", "print_list.csv"), "w", newline="", encoding="utf-8-sig") as f:
        w = csv.writer(f)
        w.writerow(["file", "qty", "size_mm", "fits_220x220x200", "volume_cm3"])
        w.writerows(rows)
    M = {n: S.to_mesh(s, 0.05 if n.startswith(("rod", "ring", "platform", "crank")) else 0.1) for n, (s, _, _) in P.items()}
    res = {"print": rows}
    res["non_watertight"] = [n for n, m in M.items() if not m.is_watertight]
    res["multi_solid"] = [n for n, (sh, pr, _) in P.items() if pr and len(sh.solids().vals()) != 1]
    fp = {}
    for tilt, az in [(0, 0)] + [(20, a) for a in range(0, 360, 45)]:
        roll, pitch = math.radians(tilt) * math.cos(math.radians(az)), math.radians(tilt) * math.sin(math.radians(az))
        for dz in (-3.0, 0.0, 3.0):
            L_up, pts = fpc_route(kin.pose(G, roll, pitch, dz))
            fp[f"{tilt}/{az}/{dz}"] = round(polylen(pts), 1)
    res["fpc_mm"] = {"home": fp["0/0/0.0"], "max": max(fp.values()), "min": min(fp.values()), "cable": 300.0}
    res["static_overlaps"] = static_overlaps(P, M)
    res["interference"] = checks(P, M)
    res["failed_pairs"] = sorted(set(FAILED))
    res["unexpected"] = {k: v for k, v in res["interference"].items()
                         if not any({kind(k.split(" x ")[0]), kind(k.split(" x ")[1])} == set(e) for e in EXPECTED)}
    res["unexpected_static"] = {k: v for k, v in res["static_overlaps"].items()
                                if not any({kind(k.split(" x ")[0]), kind(k.split(" x ")[1])} == set(e) for e in EXPECTED)}
    json.dump(res, open(os.path.join(PKG, "03_DOCS", "checks_i14.json"), "w"), indent=1, ensure_ascii=False, default=str)
    build_viewer_meshes(P, M)
    shutil.make_archive(PKG, "zip", PKG)
    print(json.dumps({k: v for k, v in res.items() if k not in ("interference", "static_overlaps")}, indent=1, ensure_ascii=False, default=str))


if __name__ == "__main__":
    main()
