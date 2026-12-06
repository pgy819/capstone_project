"""Stage 2 v0.2 - lower 3 axes: 3-RRS levelling platform under the v0.9.2-S plan B gimbal (user, 11-20).

v0.2 (user, 11-23):
  * IMU is a BNO055 (purple GY-BNO055). The hanging tab printed with the platform needed supports, so the board now
    sits on its own bracket S08 that prints flat; the platform only grows two plain walls downward (support-free
    in its upside-down print pose). Bracket ears <-> platform walls: M3 x 8 + nut, bolt horizontal.
  * Crank-rod pin loosened as the rod swung on the screw thread. The rod eye now turns on a printed flanged sleeve
    S09 (d8) whose D key sits in a recess of the crank face; the M3 x 16 clamps sleeve + crank against a captive
    nut in the crank back. The eye has 0.2 mm end play, so it never clamps the screw stack and no torque reaches
    the screw. (A boss on the crank itself would force the horn pocket into a 25 mm bridge when printing.)

v0.3 (user, 11-23): pin screw is M3 x 12 (longer screws are scarce).
  * Crank arm thinned from the back to 5.2 mm outside the hub (hub stays 7 for the horn pocket); front face and
    kinematics unchanged. Flange 2.5 -> 2.0. Stack 2.0 + 5.4 + 4.6 = 12: the tip ends flush with the nut's far face.
  * Nut pocket with print slack: across flats 6.0 (nut 5.5), depth 2.8 (nut 2.4); the screw pulls the nut onto the
    pocket floor.
  * Sleeve key now bears on the recess floor (key 1.1 > recess 1.0): v0.2 clamped on a 3.6 mm2 sliver of the shoulder.
  * D recess mouth (front face, printed on the bed) gets a 0.3 mm chamfer against elephant foot.

v0.9 (user, 12-02):
  - Servo cradles: the STS3215 case bulges on its back face -> back wall cut down to 2 corner posts + a 6 mm sill,
    big pointed windows in both side walls; clearance 0.3 -> 0.4. The case touches only along its straight edges.
  - S06 width: 178 -> 168 (the 168 mm version is the one that printed): lug ends at r 84, 3 handle bolts in a
    triangle (73.5 +-10, 80.5 0) instead of 2 x 2.

v0.8e (user, 11-28): sleeve anti-rotation back, without any recess on the crank's bed face. The sleeve flange gets
  an arm toward the crank hub; a post + d3.0 peg at 16 mm from the pin drops into a plain d3.4 through hole in the
  crank arm. The post crosses the rod plane only where the rod never goes (the rod stays >= 46 deg away from the
  hub direction over the whole +-20 deg / +-3 mm range). The peg carries any turning torque (~3 N.m in shear), so a
  sleeve that loses clamp preload still cannot turn and drag the screw head.

v0.8d (user, 11-28): handle joint too weak - the 2.2 ear + 2.2 tongue had to carry the whole base as a bending
  moment (~1.5 N.m when lifted by one handle -> ~40 MPa in each 2.2 plate). Now: a full-thickness (6 mm) lug on the
  plate rim and a 6 mm tongue on the handle that runs 14 mm in under the plate. The plate's weight bears on the tongue
  (contact), 4 bolts (2 x 2) only hold it down; each bolt still passes 2.2 + 2.2 (nut pocket from the plate top, head
  pocket from the tongue bottom). Lug half width 16: stays out of the 330 deg crank notch.

v0.8c (user, 11-28): S06 did not fit the printer (208 mm across the handle ears). The round plate shrinks instead of
  being cut: R 85 -> 70 (servo cradles end at r 62.3, feet at r 62 + 6). The crank slots now open through the rim
  (three equal notches, 120 deg apart). The handle ears move in by 18 mm with the rim; the handles (S05) keep their
  shape. 208 x 170 -> 172 x 140 mm.

v0.8b (user photo, 11-28): GY-BNO08X holes sit on ONE long edge near both ends (~2.5-3 mm in from the edge, ~20 mm
  apart), the 10-pin header on the other long edge. S08 now puts its slot row on that edge line (y -5.25 from the
  bracket centre) so the board is centred on the bracket instead of hanging 6 mm off one side; the base plate is
  narrower (19 mm). Header (+y) pins + plugs below the board, modelled where they really are.

v0.8 (user, 11-28): the IMU is a BNO085 on a GY-BNO08X board (25 x 16, two mounting holes along one long edge, pin
  header along the other long edge). S08: slots longer (hole spacing 13..25 mm, adjust at assembly); the board hangs
  under S08 with the header pins pointing down, connectors below it (modelled for the interference check).

v0.7 (user, 11-28):
  * Rod eye: the 9 x 6 body started 5.5 mm from the pin, stood 1 mm proud of the eye on the flange side and ran
    0.2 mm off the crank face, so it touched the crank early. Now the eye is a d15 boss (was d13) that alone carries
    the faces (5.0 thick, 0.2 end play as before); a fan tangent to the boss narrows to the body over 20 mm; fan and
    body are 4.0 thick, 1.2 mm clear of the crank face and flush with the eye on the flange side. Eye bottom flattened
    1 mm for the bed.
  * Crank: the 1 mm D recess for the sleeve key sat on the bed face and did not print true. The key is dropped: the
    sleeve shoulder is clamped flat on the crank face by the M3 x 12. Holding torque of that clamp (~300 N x 0.3 x
    3.4 mm = ~0.3 N.m) is ~100 x the eye's friction torque in normal running (~3 N.mm) and ~5 x even at servo stall,
    and the eye no longer turns on the screw, so nothing drives it loose. Front face: plain, 0.5 chamfer at the hole.

v0.6 (user, 11-26): GY-BNO055 measured 25 x 16 mm, two mounting holes along the long axis (spacing not measured).
  S08 gets two slots along x (hole spacing 14..23 mm fits) with rails on top that stop the M2.5 nut turning anywhere
  along the slot; the base is wide enough for the board centred or shifted up to 6 mm sideways (holes on one long
  edge).

v0.5 (user, 11-23): the steel core is dropped (hard to fit). Instead the neck is thickened d6 -> d9 (bending
  strength x3.4) and the tilt room is widened, not narrowed: the rod used to meet the ring because the 45 deg print
  cone under the ball sits outside the sphere and hits the ring's band edge (neck size was not the limit). Ball d16 ->
  d20 and the sphere is kept down to latitude -58 before the cone: rod-ring contact moves from ~22.5 deg of hand tilt
  to beyond the kinematic reach (~26.5 deg). The ball centres and every kinematic length are unchanged.
  Rod eye: B plan - relief bore d8.6 with three lands d8.2 (scrape to fit), mouths chamfered.

v0.4 (superseded by v0.5): rods broke at the neck between ball and body (d6, layers across it in the standing print). The
  outside stays the same (thicker would cut the tilt range); inside, an M3 x 16 runs down the rod axis from the ball's
  top pole as a steel core: head in a counterbore 5.5 deep (below the pole, no contact with the cup), shank threaded
  into a d2.6 pilot, spanning the neck with 5 mm below and 11 mm above it. The bending at the neck now goes into steel.

Purpose: the base is tilted by hand; three STS3215 (ID 3, 4, 5, same bus) keep the platform - and the plan B gimbal
bolted on it - level, with a BNO085 on the platform as the level sensor.

Layout (base frame: origin at the base plate top centre, z up; legs at BETA = 90, 210, 330 deg)
  base plate  d170 x 6, three servo cradles (servo stands on its far end, shaft horizontal along the tangent),
              crank slots, three feet, two bolt-on handles (0 / 180 deg)
  crank       35 mm, on the servo disc horn (crush-rib pocket + 4 radial slots, same as the Stage 1 turntable)
  rod         60 mm, eye on an M3 x 16 pin (self-taps into the crank, two jam nuts), printed ball d16 on top
  platform    ball sockets (cup in the platform boss + screwed retainer ring) at r 70, plate 5 mm, BNO085 pad,
              4 x M3 x 12 down through the plan B lower deck, cable hole
  plan B      the v0.9.2-S plan B gimbal unchanged except 4 screw holes + 1 cable hole in its lower deck

Only the user's screws: M3 x 12 / 16 (+ M3 nuts), M2.5 x 8.
Run: python stage2.py  -> ../release/stage2_lower_3axis/ (+ .zip). Needs ../release/stage1_upper_2axis/ (V092S_MODE=L python gimbal_v092s.py) first
"""
import csv
import json
import math
import os
import shutil
import sys
import tempfile

import cadquery as cq
import numpy as np
import trimesh

HERE = os.path.dirname(os.path.abspath(__file__))
MECH = os.path.dirname(HERE)
sys.path.insert(0, HERE)
import gimbal_v03 as g          # noqa: E402  helpers + STS3215 / horn dimensions
import s2_kin as kin            # noqa: E402

G = kin.Geo()
VER = "s2v09"
PKG = os.path.join(MECH, "release", "stage2_lower_3axis")
PLANB = os.path.join(MECH, "release", "stage1_upper_2axis", "01_CATIA")
BED = (220.0, 220.0, 200.0)

box, cyl_y, cyl_z = g.box, g.cyl_y, g.cyl_z

# ----------------------------------------------------------------------------- servo + cradle (leg frame: x radial, y tangent)
SV_CLR, WALL = 0.4, 3.0           # v0.9: 0.3 -> 0.4
CRADLE_POST, CRADLE_SILL, CRADLE_WIN_TOP = 4.0, 6.0, 32.0   # v0.9: back corner posts, sill, side window apex
SV_R0, SV_R1 = G.RB - g.SV_W / 2, G.RB + g.SV_W / 2          # servo case across the radius
SV_TOPZ = G.HS + g.SV_SHAFT_FROM_END                         # case top (servo stands on its far end at z = 0)
BAR_T, BAR_Y = 4.0, (-30.0, -6.0)                            # strap over the servo top (middle 4 mm, ends = EAR_T)
BAR_SCREW_Y = -18.0

# ----------------------------------------------------------------------------- bolted joints (user, 11-20)
# Every fixed joint is a protruding ear pair + M3 x 8 bolt + nut. The material a bolt passes through is at most
# JOINT_MAX in total (two EAR_T ears = 4.4); M3 x 8 = 4.4 + nut 2.4 + 1.2 spare. Ears carry 45 deg ribs beside the
# nut, and a raised hex wall (not under the nut) stops the nut turning so one hand drives the bolt.
JOINT_MAX, EAR_T = 4.5, 2.2
EAR_L, EAR_W = 9.0, 12.0          # strap ears: length out of the wall, width
RIB_T = 1.5
CRADLE_H = 1.6                    # hex wall height around the nut
STRAP_PRELOAD = 0.3               # wall ears sit this much below the servo top: the strap presses the servo

# ----------------------------------------------------------------------------- crank / rod stack along the tangent (y)
CR_Y = (2.5, 9.5)            # crank plate (horn 0.5..4.5 sits 2 mm deep in it)
EYE_Y = (9.7, 14.7)          # rod eye
ROD_Y = (10.7, 14.7)         # v0.7: fan + body 4.0 thick, 1.2 clear of the crank face, flush with the eye outside
FAN_Z = 20.0                 # v0.7: eye boss -> body fan, tangent lines up to this height
CR_HUB_R, CR_TIP_R = g.HORN_D / 2 + g.HORN_CLR + 2.6, 6.5
# v0.2 pin: flanged sleeve S09 (rod eye turns on it), D key in a crank-face recess, M3 x 16 + captive nut
PIN_BOSS_R, PIN_BORE_R = 4.0, 4.15              # sleeve d8 (PIN_BORE_R kept for reference: v0.2 bore d8.3)
BORE_RELIEF_R, BORE_LAND_R, BORE_LAND_W = 4.3, 4.1, 2.0   # v0.5 eye: relief d8.6, three lands d8.2 x 2 wide
PIN_BOSS_Y = (CR_Y[1], 14.9)                    # sleeve body; eye 9.7..14.7 -> 0.2 end play on both sides
KEY_Y, KEY_FLAT = (CR_Y[1] - 1.1, CR_Y[1]), 3.0  # D key on the sleeve end, into the crank (flat 3.0 from the axis)
CAP_Y, CAP_R = (14.9, 16.9), 5.0                # flange 2.0; r5 stays clear of the rod body (r >= 5.5 from the pin)
CAP_KEY_CLR, CAP_KEY_DEPTH = 0.15, 1.0          # v0.3: key 1.1 > recess 1.0 -> the key end carries the clamp
RECESS_CHAMFER = 0.3                            # mouth of the D recess (printed on the bed): elephant-foot relief
KEY_D = 16.0                                    # v0.8e: anti-rotation peg, distance from the pin toward the hub
KEY_POST_R, KEY_PEG_R, KEY_HOLE_R = 3.0, 1.5, 1.7   # post d6 through the rod plane, peg d3.0 into a d3.4 hole
KEY_ARM_HW = 3.0                                # flange arm half width
PIN_SCREW_L = 12.0                              # v0.3: M3 x 12
TIP_T = 5.2                                     # v0.3: crank arm thickness outside the hub (front face stays at CR_Y[1])
TIP_Y0 = CR_Y[1] - TIP_T                        # back face of the thinned arm
PIN_NUT_AF, PIN_NUT_DEPTH = 6.0, 2.8            # v0.3: nut pocket with print slack (nut 5.5 AF x 2.4)
PIN_NUT_Y = (TIP_Y0, TIP_Y0 + PIN_NUT_DEPTH)    # hex pocket from the arm back face, nut pulled to its floor
PIN_HEAD_Y = CAP_Y[1]                           # head on the flange -> tip at y 4.9 = far face of the nut
EYE_R, ROD_W = 7.5, 9.0     # v0.7: eye d15 (was d13)
EYE_FLAT = 1.0               # v0.7: flat under the eye for the bed (rod prints standing)
BALL_R, CUP_CLR = 10.0, 0.15       # v0.5: d20 (was d16)
NECK_R = 4.4                 # v0.5: d8.8 (was d6)
BALL_LAT = 58.0              # sphere kept down to this latitude below the equator (overhang angle when printed)
ROD_TOP_BODY = G.L - 12.0    # body -> neck
CORE_L, CORE_SEAT = 16.0, G.L + BALL_R - 5.5   # v0.4 steel core M3 x 16: head seat 5.5 under the ball's top pole

# ----------------------------------------------------------------------------- platform (platform frame: z 0 = ball centres)
PT_Z = (10.0, 15.0)          # plate
BOSS_R, RING_H = 14.0, 5.0
RING_ZR = -4.0               # lowest point of the ring's sphere band (holds the ball); chamfer below it
RING_CH_DEG = 45.0           # chamfer under the band, measured from the vertical (larger = more tilt room)
RING_SCREW = 18.0            # retainer bolts at +-RING_SCREW along the leg tangent (out of the rod's swing), on ears
RING_EAR = (12.0, 24.0, 6.0)  # ear from / to (tangent) and half width (radial)
CABLE_HOLE = (19.0, 2.0, 10.0)                    # platform x, y, r
# v0.2 IMU: BNO055 on bracket S08 (printed flat), bracket ears bolted (along x) to two walls under the plate
BNO = (-18.0, 0.0)                                # bracket centre (platform xy)
BOARD = (25.0, 16.0)                              # GY-BNO08X (BNO085) outline, measured 11-26 (long side along x)
SLOT_X = (6.5, 12.5)                              # v0.8: M2.5 slots |x| range -> hole spacing 13..25 mm
HDR_N_W = 25.4                                    # v0.8: pin header along one long edge (up to 10 pins, 2.54 pitch)
SLOT_W = 2.8
HOLE_EDGE = 2.75                                  # v0.8b: hole row in from the board's long edge (photo, ~2.5-3)
HOLE_Y = -(BOARD[1] / 2 - HOLE_EDGE)              # v0.8b: hole row y (bracket frame); the header is on the +y edge
BNO_HOLES = [(sx * 9.75, HOLE_Y) for sx in (-1, 1)]   # v0.8b: holes for the joint check (spacing ~19.5, photo)
IMU_EAR_IN = 17.0                                 # bracket ear inner face, +-x from the bracket centre
IMU_GAP = 0.2                                     # bracket ear <-> platform wall (the bolt pulls them together)
IMU_EAR_W = 8.0                                   # half width (y) of ears and walls
IMU_EAR_TOP = PT_Z[0] - 0.5                       # ear tops stop 0.5 under the plate
IMU_BASE_Z = (-2.0, -2.0 + EAR_T)                 # bracket base; the board hangs under it
IMU_JZ = IMU_BASE_Z[1] + (g.NUT_POCKET_AF + 2.4) / 2   # bolt axis: the nut wall stands on the base (no overhang)
IMU_WALL_BOT = IMU_JZ - 5.5

# plan B: platform centre under its centre of mass, deck bottom on the plate top
PB_CX, PB_CY = -27.0, -6.0
PB_DECK_BOT = -63.2
PB_SHIFT = (-PB_CX, -PB_CY, PT_Z[1] - PB_DECK_BOT)
DECK_SCREWS_PB = [(-26.0, 39.0), (13.0, -30.0), (-65.0, -51.0), (-5.0, 12.0)]    # free spots found on the deck (plan B xy)
DECK_SCREWS = [(x + PB_SHIFT[0], y + PB_SHIFT[1]) for x, y in DECK_SCREWS_PB]

# ----------------------------------------------------------------------------- base
BASE_R, BASE_T = 70.0, 6.0                          # v0.8c: R 85 -> 70 (cradles r 62.3, feet r 68)
FEET = [(a, 62.0) for a in (60.0, 120.0, 270.0)]
HANDLE_ANGLES = (0.0, 180.0)
HANDLE_SCREWS = [(73.5, -10.0), (73.5, 10.0), (80.5, 0.0)]   # v0.9: 3 bolts in a triangle (lug ends at r 84 -> plate 168 wide)
HANDLE_Z = (-16.0, -6.0)
HANDLE_EAR = (56.0, 84.0, 22.0)                     # v0.9: lug to r 84 (plate 168 wide = the size that printed), tongue from 56
LUG_HW = 16.0                                       # v0.8d: plate lug / handle tongue half width
TONGUE_Z = (-12.0, -6.0)                            # v0.8d: handle tongue (6 mm) under the plate
JWEB = 2.2                                          # v0.8d: web left under each nut / head pocket
DECK_CB = (3.25, 1.0)                               # counterbore in the plan B deck top: deck passes 3.2 -> 2.2


def deg(a):
    return math.degrees(a)


def to_leg(shape, i):
    return shape.rotate((0, 0, 0), (0, 0, 1), deg(G.betas()[i]))


def sphere(r, x=0.0, y=0.0, z=0.0):
    return cq.Workplane("XY").sphere(r).translate((x, y, z))


def nut_cradle(x, y, z_face, up=True, af=None):
    """Raised hex wall around a nut seat on the face at z_face (the bolt does not pass through it)."""
    af = af or g.NUT_POCKET_AF
    z0, z1 = (z_face, z_face + CRADLE_H) if up else (z_face - CRADLE_H, z_face)
    return g.hex_z(af + 2.4, z0, z1, x, y).cut(g.hex_z(af, z0 - 1, z1 + 1, x, y))


def ribs_x(x_wall, x_tip, y_list, z_top, up=True):
    """45 deg triangular ribs (RIB_T thick) between a wall face at x_wall and an ear tip at x_tip, under (or over)
    an ear whose face is z_top."""
    out = None
    ln = abs(x_tip - x_wall)
    s = 1 if x_tip > x_wall else -1
    for y in y_list:
        zf = z_top - ln if up else z_top + ln
        pts = [(x_wall, z_top), (x_wall + s * ln, z_top), (x_wall, zf)]
        r = cq.Workplane("XZ").polyline(pts).close().extrude(-RIB_T).translate((0, y, 0))
        out = r if out is None else out.union(r)
    return out


# ============================================================================= bought parts (leg frame)
def servo_leg():
    s = g.servo_z_up().rotate((0, 0, 0), (0, 1, 0), 90).rotate((0, 0, 0), (0, 0, 1), 90)
    return s.translate((G.RB, 0, G.HS))


def horn_leg():
    return cyl_y(g.HORN_D / 2, g.HORN_GAP, g.HORN_GAP + g.HORN_T, G.RB, G.HS)


def bno_board():
    """GY-BNO08X (BNO085) under the bracket base, parts down; header along the +y long edge, pins + plugs below."""
    x, y = BNO
    zb = IMU_BASE_Z[0]
    bx, by = BOARD[0] / 2, BOARD[1] / 2
    m = box(x - bx, x + bx, y - by, y + by, zb - 1.6, zb).union(box(x - 4, x + 4, y - 3, y + 4, zb - 1.6 - 1.2, zb - 1.6))
    hy = y + by - 2.0                                 # header pin row ~2 mm in from the +y edge (photo)
    m = m.union(box(x - HDR_N_W / 2, x + HDR_N_W / 2, hy - 1.3, hy + 1.3, zb - 1.6 - 16.0, zb - 1.6))   # header + plugs
    return m


# ============================================================================= printed parts
def cradle_leg():
    """Servo cradle in the leg frame (grows from the base plate top): side walls across the radius, 1 mm lips in
    front of the shaft-face ledge, back wall with the connector opening, two strap posts."""
    c, t = SV_CLR, WALL
    r0, r1 = SV_R0 - c, SV_R1 + c
    y0 = -g.SV_H - c                     # back face of the case
    z1 = SV_TOPZ
    k = box(r0 - t, r0, y0 - t, 0, 0, z1).union(box(r1, r1 + t, y0 - t, 0, 0, z1))
    i = g.SV_CAP_INSET
    k = k.union(box(r0, SV_R0 + i - c, -g.SV_CAP_H, 0, 0, z1)).union(box(SV_R1 - i + c, r1, -g.SV_CAP_H, 0, 0, z1))
    # v0.9 (user, 12-02): the STS3215 case bulges on its back face -> back wall reduced to two corner posts + a sill;
    # big windows in both side walls (pointed tops, print without support). The case only touches the cradle along
    # its straight edges (corners), like the Stage 1 tilt servo.
    pw = CRADLE_POST
    back = box(r0 - t, r0 + pw, y0 - t, y0, 0, z1).union(box(r1 - pw, r1 + t, y0 - t, y0, 0, z1))
    back = back.union(box(r0 - t, r1 + t, y0 - t, y0, 0, CRADLE_SILL))
    k = k.union(back)
    ya, yb = y0 + 3.5, -g.SV_CAP_H - 3.0
    hw = (yb - ya) / 2
    z_a, z_b = CRADLE_SILL + 1.0, CRADLE_WIN_TOP - hw
    win = (cq.Workplane("YZ").polyline([(ya, z_a), (yb, z_a), (yb, z_b), ((ya + yb) / 2, z_b + hw), (ya, z_b)]).close()
           .extrude(r1 + t + 2 - (r0 - t - 2)).translate((r0 - t - 1, 0, 0)))
    k = k.cut(win)
    # strap ears out of both side walls (top EAR_T below the servo top - preload), ribs underneath, nut below
    ze = z1 - STRAP_PRELOAD
    for xw, xt in ((r0 - t, r0 - t - EAR_L), (r1 + t, r1 + t + EAR_L)):
        e = box(min(xw, xt), max(xw, xt), BAR_SCREW_Y - EAR_W / 2, BAR_SCREW_Y + EAR_W / 2, ze - EAR_T, ze)
        e = e.union(ribs_x(xw, xt, (BAR_SCREW_Y - EAR_W / 2, BAR_SCREW_Y + EAR_W / 2 - RIB_T), ze - EAR_T))
        xh = (xw + xt) / 2 + (1.0 if xt > xw else -1.0)
        e = e.union(nut_cradle(xh, BAR_SCREW_Y, ze - EAR_T, up=False))
        k = k.union(e.cut(cyl_z(1.7, ze - 20, ze + 1, xh, BAR_SCREW_Y)))
    return k


def strap_holes():
    c, t = SV_CLR, WALL
    r0, r1 = SV_R0 - c, SV_R1 + c
    return [(r0 - t - EAR_L / 2 - 1.0, BAR_SCREW_Y), (r1 + t + EAR_L / 2 + 1.0, BAR_SCREW_Y)]


def bar_leg():
    """Strap: EAR_T thick over its whole span (ends on the wall ears), 4 mm in the middle over the servo."""
    r0, r1 = SV_R0 - SV_CLR - WALL - EAR_L, SV_R1 + SV_CLR + WALL + EAR_L
    z0 = SV_TOPZ
    b = box(r0, r1, BAR_SCREW_Y - EAR_W / 2, BAR_SCREW_Y + EAR_W / 2, z0, z0 + EAR_T).edges("|Z").fillet(2.0)
    b = b.union(box(SV_R0 - SV_CLR, SV_R1 + SV_CLR, BAR_Y[0], BAR_Y[1], z0, z0 + BAR_T).edges("|Z").fillet(2.0))
    for x, y in strap_holes():
        b = b.cut(cyl_z(1.7, z0 - 1, z0 + 10, x, y))
    return b


def base_plate():
    b = cyl_z(BASE_R, -BASE_T, 0)
    for i in range(3):
        b = b.union(to_leg(cradle_leg(), i))
        # slot under the crank / rod eye (they dip close to the plate beyond 15 deg)
        b = b.cut(to_leg(box(48.0, BASE_R + 8.0, 1.0, 21.0, -BASE_T - 1, 0.5).edges("|Z").fillet(4.0), i))   # v0.8c: open notch
    for a, r in FEET:
        x, y = g.polar(a, r)
        b = b.union(cyl_z(6.0, HANDLE_Z[0], -BASE_T + 0.01, x, y))
    for a in HANDLE_ANGLES:
        # v0.8d: full-thickness lug on the rim, nut pockets from the top leaving JWEB above the plate bottom
        r1 = HANDLE_EAR[1]
        e = box(BASE_R - 3.0, r1, -LUG_HW, LUG_HW, -BASE_T, 0).edges("|Z").fillet(4.0)
        cut = None
        for rr, tt in HANDLE_SCREWS:
            c = g.hex_z(g.NUT_POCKET_AF, -BASE_T + JWEB, 1, rr, tt).union(cyl_z(1.7, -BASE_T - 1, 1, rr, tt))
            cut = c if cut is None else cut.union(c)
        b = b.union(e.rotate((0, 0, 0), (0, 0, 1), a)).cut(cut.rotate((0, 0, 0), (0, 0, 1), a))
    b = b.cut(cyl_z(12.0, -BASE_T - 1, 1))                    # centre opening: cable slack / hand under the platform
    return b


def handle(a_deg):
    """Grip loop (10 mm) + a thin tongue (EAR_T) under the base-plate ear; bolts up from below, nut on the ear."""
    r0, r1, hw = HANDLE_EAR
    tongue = box(r0, r1 + 2.0, -LUG_HW, LUG_HW, *TONGUE_Z).edges("|Z").fillet(4.0)    # v0.8d: 6 mm, under the plate
    grip = box(r1, r1 + 46.0, -hw - 6.0, hw + 6.0, *HANDLE_Z).edges("|Z").fillet(8.0)
    grip = grip.cut(box(r1 + 8.0, r1 + 34.0, -hw, hw, HANDLE_Z[0] - 1, HANDLE_Z[1] + 1).edges("|Z").fillet(6.0))
    h = tongue.union(grip)
    for rr, tt in HANDLE_SCREWS:
        h = h.cut(cyl_z(1.7, HANDLE_Z[0] - 1, HANDLE_Z[1] + 1, rr, tt))
        h = h.cut(cyl_z(3.3, TONGUE_Z[0] - 1, TONGUE_Z[1] - JWEB, rr, tt))               # head pocket from below
    return h.rotate((0, 0, 0), (0, 0, 1), a_deg)


def crank_leg0():
    """Crank at alpha = 0 (pointing +x) in the leg frame."""
    y0, y1 = CR_Y
    pts = [(G.RB, G.HS - 11.0), (G.RB + G.A, G.HS - CR_TIP_R + 0.5), (G.RB + G.A, G.HS + CR_TIP_R - 0.5), (G.RB, G.HS + 11.0)]
    arm = cq.Workplane("XZ").polyline(pts).close().extrude(-(y1 - y0)).translate((0, y0, 0))
    k = cyl_y(CR_HUB_R, y0, y1, G.RB, G.HS).union(arm).union(cyl_y(CR_TIP_R, y0, y1, G.RB + G.A, G.HS))
    k = k.cut(g.horn_pocket(y0 - 0.1, g.HORN_GAP + g.HORN_T, "y").translate((G.RB, 0, G.HS)))
    k = k.cut(g.horn_slots(y0 - 1, y1 + 1, g.HORN_GAP + g.HORN_T + 2.0, "y").translate((G.RB, 0, G.HS)))
    k = k.cut(cyl_y(3.5, y0 - 1, y1 + 1, G.RB, G.HS))                         # horn centre screw
    # v0.2 pin: D recess for the sleeve key in the front face, M3 clearance, captive nut in the back face
    x, z = G.RB + G.A, G.HS
    # v0.3: arm thinned from the back outside the hub (step on the top side in the print pose: no overhang)
    k = k.cut(box(G.RB + CR_HUB_R + 1.0, G.RB + G.A + CR_TIP_R + 1, y0 - 1, TIP_Y0, G.HS - 20, G.HS + 20))
    # v0.7: no D recess on the bed face any more - plain face, 0.5 chamfer at the hole
    k = k.cut(cq.Workplane("XZ").workplane(offset=-(y1 + 0.01)).center(x, z).circle(1.7 + 0.5)
              .workplane(offset=0.5 + 0.01).circle(1.7).loft())
    k = k.cut(cyl_y(1.7, y0 - 1, y1 + 1, x, z))
    # v0.8e: plain through hole for the sleeve's anti-rotation peg (0.5 chamfer at the bed face like the pin hole)
    xk = x - KEY_D
    k = k.cut(cyl_y(KEY_HOLE_R, y0 - 1, y1 + 1, xk, z))
    k = k.cut(cq.Workplane("XZ").workplane(offset=-(y1 + 0.01)).center(xk, z).circle(KEY_HOLE_R + 0.5)
              .workplane(offset=0.5 + 0.01).circle(KEY_HOLE_R).loft())
    k = k.cut(hex_y(PIN_NUT_AF, PIN_NUT_Y[0] - 1, PIN_NUT_Y[1], x, z))
    return k


def hex_y(af, y0, y1, x, z):
    """Hex prism along y (flats parallel to the crank arm)."""
    return g.hex_z(af, 0, y1 - y0, 0, 0, rot=90).rotate((0, 0, 0), (1, 0, 0), -90).translate((x, y0, z))


def d_key(r, flat, y0, y1):
    """D shape on the pin axis: cylinder r cut flat at `flat` from the axis on the outer (+x) side."""
    x, z = G.RB + G.A, G.HS
    return cyl_y(r, y0, y1, x, z).cut(box(x + flat, x + r + 1, y0 - 1, y1 + 1, z - r - 1, z + r + 1))


def cap_leg0():
    """S09 pin sleeve: flange (screw head side) + d8 sleeve the rod eye turns on + D key into the crank recess.
    The key stops it turning with the rod, so the screw head never turns."""
    x, z = G.RB + G.A, G.HS
    c = cyl_y(CAP_R, *CAP_Y, x, z).union(cyl_y(PIN_BOSS_R, PIN_BOSS_Y[0], CAP_Y[0] + 0.01, x, z))
    # v0.8e: flange arm toward the hub + post (stops 0.2 above the crank face) + peg into the crank's d3.4 hole
    xk = x - KEY_D
    c = c.union(box(xk, x, *CAP_Y, z - KEY_ARM_HW, z + KEY_ARM_HW)).union(cyl_y(KEY_POST_R, *CAP_Y, xk, z))
    c = c.union(cyl_y(KEY_POST_R, PIN_BOSS_Y[0] + 0.2, CAP_Y[0] + 0.01, xk, z))
    c = c.union(cyl_y(KEY_PEG_R, TIP_Y0 + 0.8, PIN_BOSS_Y[0] + 0.21, xk, z))
    return c.cut(cyl_y(1.7, PIN_BOSS_Y[0] - 1, CAP_Y[1] + 1, x, z))     # flat shoulder clamps on the crank


def pin_leg0():
    """M3 x 12 (head on the flange) + nut pulled onto the floor of the crank's back pocket."""
    x, z = G.RB + G.A, G.HS
    s = cyl_y(2.75, PIN_HEAD_Y, PIN_HEAD_Y + 3.0, x, z).union(cyl_y(1.5, PIN_HEAD_Y - PIN_SCREW_L, PIN_HEAD_Y, x, z))
    return s.union(hex_y(g.NUT_AF, PIN_NUT_Y[1] - g.NUT_H, PIN_NUT_Y[1], x, z))


def rod_local():
    """Rod: pin axis along y through the origin, rod along +z, ball centre (0, T_OFF, L). Printed standing up."""
    yc = G.T_OFF
    # v0.7: d15 eye boss (5.0 thick) + fan tangent to it narrowing to the 9-wide body (4.0 thick)
    r = cyl_y(EYE_R, *EYE_Y).cut(box(-20, 20, EYE_Y[0] - 1, EYE_Y[1] + 1, -20, -EYE_R + EYE_FLAT))
    px, pz = ROD_W / 2, FAN_Z
    d = math.hypot(px, pz)
    th = math.atan2(pz, px) - math.acos(EYE_R / d)           # right tangent point on the boss
    tx, tz = EYE_R * math.cos(th), EYE_R * math.sin(th)
    fan = (cq.Workplane("XZ").polyline([(tx, tz), (px, pz), (-px, pz), (-tx, tz), (0, 0)]).close()
           .extrude(-(ROD_Y[1] - ROD_Y[0])).translate((0, ROD_Y[0], 0)))
    r = r.union(fan).union(box(-ROD_W / 2, ROD_W / 2, *ROD_Y, FAN_Z - 0.01, ROD_TOP_BODY + 0.01))
    la = math.radians(BALL_LAT)
    zc = G.L - BALL_R * math.sin(la)                       # sphere kept down to latitude -BALL_LAT
    rc = BALL_R * math.cos(la)
    zn = zc - (rc - NECK_R)                                # 45 deg cone down to the neck
    # v0.5: body -> neck as a 45 deg cone from r 3 (inside the 9 x 6 body) out to the neck, then a straight neck.
    # (A rect -> circle loft wider than the body in y failed to fuse and split the rod in two.)
    r0 = (ROD_Y[1] - ROD_Y[0]) / 2 - 0.05                    # v0.7: flare starts inside the 4.0 body
    h0 = NECK_R - r0
    flare = (cq.Workplane("XY").workplane(offset=ROD_TOP_BODY - h0 - 0.5).center(0, (ROD_Y[0] + ROD_Y[1]) / 2).circle(r0)
             .workplane(offset=h0).circle(NECK_R).loft())
    r = r.union(flare).union(cyl_z(NECK_R, ROD_TOP_BODY - 0.5, zn + 0.01, 0, yc))
    cone = (cq.Workplane("XY").workplane(offset=zn).center(0, yc).circle(NECK_R)
            .workplane(offset=zc - zn).circle(rc).loft())
    ball = (sphere(BALL_R, 0, yc, G.L).cut(box(-20, 20, yc - 20, yc + 20, G.L - 30, zc))
            .cut(box(-20, 20, yc - 20, yc + 20, G.L + BALL_R - 0.05, G.L + 30)))   # 0.05 flat: clean mesh pole
    r = r.union(cone).union(ball)
    # v0.5 pin bore: relief d8.6 everywhere + 3 lands at d8.2 (B plan). The rod prints standing, so the bore is a
    # horizontal hole: its lower half is stair-stepped and its roof is a teardrop. The lands sit where the print is
    # accurate: a flat roof (short bridge) on top and two steep walls at 210 / 330 deg. A tight fit is fixed by
    # scraping the three lands, not the whole bore. Both mouths chamfered 0.4.
    return r.cut(eye_bore())


def eye_bore():
    """Cavity of the rod eye (rod frame: pin axis along y through the origin, z = print up)."""
    h, y0, y1 = BORE_RELIEF_R, EYE_Y[0] - 1, EYE_Y[1] + 1
    tear = (cq.Workplane("XZ").polyline([(-h * 0.7071, h * 0.7071), (0, h * 1.4142), (h * 0.7071, h * 0.7071), (0, 0)])
            .close().extrude(-(y1 - y0)).translate((0, y0, 0)))
    cav = cyl_y(h, y0, y1).union(tear).cut(box(-10, 10, y0 - 1, y1 + 1, BORE_LAND_R, 10))   # flat roof = top land
    for a in (210.0, 330.0):
        land = box(BORE_LAND_R, h + 1.0, y0 - 1, y1 + 1, -BORE_LAND_W / 2, BORE_LAND_W / 2)
        cav = cav.cut(land.rotate((0, 0, 0), (0, 1, 0), -a))
    for ya, sg in ((EYE_Y[0], 1), (EYE_Y[1], -1)):          # 0.4 mouth chamfers
        cone = (cq.Workplane("XZ").workplane(offset=-(ya - sg * 0.0)).circle(h + 0.4)
                .workplane(offset=-sg * 0.4).circle(h).loft())
        cav = cav.union(cone)
    return cav


def rod_core():
    """M3 x 16 steel core in the rod frame (head 5.5 x 3 on the seat)."""
    yc = G.T_OFF
    return cyl_z(2.75, CORE_SEAT, CORE_SEAT + 3.0, 0, yc).union(cyl_z(1.5, CORE_SEAT - CORE_L, CORE_SEAT, 0, yc))


def ball_local(i):
    return kin.ball_local(G, G.betas()[i])


def at_ball(shape, i):
    """Shape built at a ball centre in leg axes (x radial, y tangent) -> platform frame."""
    p = ball_local(i)
    return to_leg(shape, i).translate((float(p[0]), float(p[1]), 0.0))


def cup_cutter():
    """Ball seat (sphere + clearance) without its top pole (a 0.05 mm flat keeps the exported mesh closed)."""
    rc = BALL_R + CUP_CLR
    return sphere(rc).cut(box(-20, 20, -20, 20, rc - 0.05, 20))


def ring_local():
    r = cyl_z(BOSS_R, -RING_H, 0).cut(cup_cutter())
    # 45 deg chamfer on the lower edge of the opening: the ball's 45 deg print cone and the neck clear it up to
    # 30 deg of rod tilt; the sphere band z 0..-4 still holds the ball (opening r 7.1 < ball r 8)
    zr = RING_ZR
    rr = math.sqrt((BALL_R + CUP_CLR) ** 2 - zr * zr)
    ch = (cq.Workplane("XY").workplane(offset=-RING_H - 1.0).circle(rr + (RING_H + 1.0 + zr) * math.tan(math.radians(RING_CH_DEG)))
          .workplane(offset=RING_H + 1.0 + zr).circle(rr).loft())
    r = r.cut(ch)
    y0, y1, hx = RING_EAR
    for s in (-1, 1):
        e = box(-hx, hx, *sorted((s * y0, s * y1)), -EAR_T, 0).edges("|Z").fillet(2.0)
        r = r.union(e.cut(cup_cutter())).cut(cyl_z(1.7, -RING_H - 1, 1, 0, s * RING_SCREW))
    return r


def boss_ears():
    """Platform side of the retainer joint: ears on the boss bottom, ribs and nut wall on top (open above: the
    ears reach past the plate arm)."""
    y0, y1, hx = RING_EAR
    out = None
    for s in (-1, 1):
        e = box(-hx, hx, *sorted((s * y0, s * y1)), 0, EAR_T).edges("|Z").fillet(2.0)
        for xr in (-hx, hx - RIB_T):
            yw, yt = s * (BOSS_R - 1.0), s * (BOSS_R - 1.0 + 6.0)
            pts = [(yw, EAR_T), (yt, EAR_T), (yw, EAR_T + 6.0)]
            e = e.union(cq.Workplane("YZ").polyline(pts).close().extrude(RIB_T).translate((xr, 0, 0)))
        e = e.union(nut_cradle(0, s * RING_SCREW, EAR_T, up=True))
        e = e.cut(cyl_z(1.7, -1, EAR_T + 3, 0, s * RING_SCREW))
        out = e if out is None else out.union(e)
    return out


def platform():
    p = cyl_z(46.0, *PT_Z)
    for i in range(3):
        b = ball_local(i)
        a = math.degrees(math.atan2(b[1], b[0]))
        ln = float(np.hypot(b[0], b[1]))
        arm = box(0, ln, -14.0, 14.0, *PT_Z).rotate((0, 0, 0), (0, 0, 1), a)
        p = p.union(arm).union(at_ball(cyl_z(BOSS_R, 0, PT_Z[1]), i)).union(at_ball(boss_ears(), i))
    p = p.union(imu_walls())
    # cuts
    for i in range(3):
        p = p.cut(at_ball(cup_cutter(), i))
    web = PT_Z[1] - EAR_T          # deck bolts: plate web EAR_T under the deck, nut in a hex seat from below
    for x, y in DECK_SCREWS:
        p = p.cut(cyl_z(1.7, PT_Z[0] - 1, PT_Z[1] + 1, x, y)).cut(g.hex_z(g.NUT_POCKET_AF, PT_Z[0] - 1, web, x, y))
    p = p.cut(imu_bolt_holes(down=True))
    p = p.cut(cyl_z(CABLE_HOLE[2], PT_Z[0] - 5, PT_Z[1] + 1, CABLE_HOLE[0], CABLE_HOLE[1]))
    return p


# ============================================================================= IMU bracket (v0.2)
def wall_x_span(s):
    """x range of the platform wall on side s (+-1)."""
    a, b = IMU_EAR_IN + EAR_T + IMU_GAP, IMU_EAR_IN + 2 * EAR_T + IMU_GAP
    return tuple(sorted((BNO[0] + s * a, BNO[0] + s * b)))


def ear_x_span(s):
    return tuple(sorted((BNO[0] + s * IMU_EAR_IN, BNO[0] + s * (IMU_EAR_IN + EAR_T))))


def imu_bolt_holes(down):
    """M3 clearance along x through both joints, teardrop pointing to the print's up direction (platform: -z)."""
    bx, by = BNO
    x0, x1 = bx - IMU_EAR_IN - 2 * EAR_T - IMU_GAP - 2, bx + IMU_EAR_IN + 2 * EAR_T + IMU_GAP + 2
    r = 1.7
    sgn = -1 if down else 1
    tear = (cq.Workplane("YZ").polyline([(-r * 0.7071, sgn * r * 0.7071), (0, sgn * r * 1.4142),
                                          (r * 0.7071, sgn * r * 0.7071), (0, 0)]).close()
            .extrude(x1 - x0).translate((x0, by, IMU_JZ)))
    return g.cyl_x(r, x0, x1, IMU_JZ, by).union(tear)


def imu_walls():
    """Two plain walls hanging from the plate (grow upward in the upside-down platform print), 45 deg ribs on the
    outer faces at the wall ends (clear of the bolt head)."""
    bx, by = BNO
    out = None
    for s in (-1, 1):
        x0, x1 = wall_x_span(s)
        w = box(x0, x1, by - IMU_EAR_W, by + IMU_EAR_W, IMU_WALL_BOT, PT_Z[0] + 0.01)
        xo = x0 if s < 0 else x1                      # outer face
        for yr in (by - IMU_EAR_W, by + IMU_EAR_W - RIB_T):
            pts = [(xo, PT_Z[0] + 0.01), (xo + s * 4.0, PT_Z[0] + 0.01), (xo, PT_Z[0] - 4.0)]
            w = w.union(cq.Workplane("XZ").polyline(pts).close().extrude(-RIB_T).translate((0, yr, 0)))
        out = w if out is None else out.union(w)
    return out


def imu_bracket():
    """S08 (platform frame): base plate (board bolted under it, M2.5 nuts on top in hex walls) + two ears that sit
    inside the platform walls; M3 nut in a hex wall on each ear's inner face. Prints as is: base on the bed."""
    bx, by = BNO
    z0, z1 = IMU_BASE_Z
    hx = IMU_EAR_IN + EAR_T
    hw = BOARD[1] / 2 + 1.5
    k = box(bx - hx, bx + hx, by - hw, by + hw, z0, z1).edges("|Z").fillet(2.0)
    af = g.NUT_POCKET_AF
    for s in (-1, 1):
        x0, x1 = ear_x_span(s)
        k = k.union(box(x0, x1, by - IMU_EAR_W, by + IMU_EAR_W, z1 - 0.01, IMU_EAR_TOP))
        xi = x1 if s < 0 else x0                      # inner face
        for yr in (by - IMU_EAR_W, by + IMU_EAR_W - RIB_T):
            pts = [(xi, z1 - 0.01), (xi - s * 4.0, z1 - 0.01), (xi, z1 + 4.0)]
            k = k.union(cq.Workplane("XZ").polyline(pts).close().extrude(-RIB_T).translate((0, yr, 0)))
        # hex wall around the nut on the inner face, flats top / bottom: it stands on the base (no overhang)
        ring_x = tuple(sorted((xi, xi - s * CRADLE_H)))
        ring = (cq.Workplane("YZ").polygon(6, (af + 2.4) / math.cos(math.pi / 6)).extrude(CRADLE_H)
                .cut(cq.Workplane("YZ").polygon(6, af / math.cos(math.pi / 6)).extrude(CRADLE_H))
                .translate((ring_x[0], by, IMU_JZ)))
        k = k.union(ring)
    k = k.cut(imu_bolt_holes(down=False))
    # v0.6: two slots along x (any hole spacing 14..23), M2.5 x 8 up through board 1.6 + base 2.2; the nut sits
    # between two rails on top (flats against the rails) so it cannot turn anywhere along the slot
    af = g.M25_POCKET_AF
    hy = by + HOLE_Y
    for sx in (-1, 1):
        xa, xb = sorted((bx + sx * SLOT_X[0], bx + sx * SLOT_X[1]))
        for sy in (-1, 1):
            y0 = hy + sy * af / 2
            k = k.union(box(xa - 2.0, xb + 2.0, *sorted((y0, y0 + sy * 1.2)), z1 - 0.01, z1 + CRADLE_H))
        slot = box(xa, xb, hy - SLOT_W / 2, hy + SLOT_W / 2, z0 - 1, z1 + 3)
        slot = slot.union(cyl_z(SLOT_W / 2, z0 - 1, z1 + 3, xa, hy)).union(cyl_z(SLOT_W / 2, z0 - 1, z1 + 3, xb, hy))
        k = k.cut(slot)
    return k


def imu_nuts_bolts():
    """M3 x 8 heads on the walls + nuts in the bracket's hex walls (reference, for the interference check)."""
    bx, by = BNO
    out = None
    for s in (-1, 1):
        wx0, wx1 = wall_x_span(s)
        xo = wx0 if s < 0 else wx1
        ex0, ex1 = ear_x_span(s)
        xi = ex1 if s < 0 else ex0
        head = g.cyl_x(2.75, *sorted((xo, xo + s * 3.0)), IMU_JZ, by)
        shank = g.cyl_x(1.5, *sorted((xo, xo - s * 8.0)), IMU_JZ, by)
        nut = (cq.Workplane("YZ").polygon(6, g.NUT_AF / math.cos(math.pi / 6)).extrude(g.NUT_H)
               .translate((min(xi, xi - s * g.NUT_H), by, IMU_JZ)))
        o = head.union(shank).union(nut)
        out = o if out is None else out.union(o)
    return out


# ============================================================================= plan B
PB_PARTS = ["lower_deck", "top_deck", "pan_cage", "driver_frame", "turntable", "arm_servo", "arm_idle", "tilt_cradle"]
PB_REFS = ["pan_servo", "tilt_servo", "pi5_stack", "nucleo_f401re", "fe_urt_1", "camera", "pan_horn", "tilt_horn",
           "fasteners_base", "fasteners_sa", "fasteners_pan", "fasteners_tilt", "laser_hw493"]


def planb_shape(name):
    sub = "parts" if name in PB_PARTS else "reference"
    return cq.importers.importStep(os.path.join(PLANB, sub, name + ".step"))


def lower_deck_s2():
    """Plan B lower deck + 4 M3 clearance holes (platform screws) + the cable hole over the platform's."""
    d = planb_shape("lower_deck")
    top = PB_DECK_BOT + 3.2
    for x, y in DECK_SCREWS_PB:
        d = d.cut(cyl_z(1.7, PB_DECK_BOT - 1, PB_DECK_BOT + 10, x, y))
        d = d.cut(cyl_z(DECK_CB[0], top - DECK_CB[1], top + 6.0, x, y))       # head seat: the bolt passes 2.2
    cx, cy = CABLE_HOLE[0] - PB_SHIFT[0], CABLE_HOLE[1] - PB_SHIFT[1]
    d = d.cut(cyl_z(CABLE_HOLE[2], PB_DECK_BOT - 1, PB_DECK_BOT + 10, cx, cy))
    return d


# ============================================================================= assembly at a pose
def parts_local():
    """Every part in its own moving frame. groups: base | crank<i> (leg frame, alpha = 0) | rod (rod frame) |
    platform (platform frame)."""
    P = {}
    P["base_plate"] = (base_plate(), True, "base")
    for k, a in enumerate(HANDLE_ANGLES):
        P[f"handle_{k + 1}"] = (handle(a), True, "base")
    for i in range(3):
        P[f"strap_{i + 1}"] = (to_leg(bar_leg(), i), True, "base")
        P[f"servo_{i + 3}"] = (to_leg(servo_leg(), i), False, "base")
        P[f"crank_{i + 1}"] = (crank_leg0(), True, f"crank{i}")
        P[f"horn_{i + 3}"] = (horn_leg(), False, f"crank{i}")
        P[f"pin_{i + 1}"] = (pin_leg0(), False, f"crank{i}")
        P[f"cap_{i + 1}"] = (cap_leg0(), True, f"crank{i}")
        P[f"rod_{i + 1}"] = (rod_local(), True, f"rod{i}")
        P[f"ring_{i + 1}"] = (at_ball(ring_local(), i), True, "platform")
    P["platform"] = (platform(), True, "platform")
    P["imubracket"] = (imu_bracket(), True, "platform")
    P["imubolts"] = (imu_nuts_bolts(), False, "platform")
    P["bno085"] = (bno_board(), False, "platform")
    for n in PB_PARTS + PB_REFS:
        s = lower_deck_s2() if n == "lower_deck" else planb_shape(n)
        P["pb_" + n] = (s.translate(PB_SHIFT), n in PB_PARTS, "platform")
    return P


def frames(q):
    """4x4 transforms of every group for an IK solution q (base frame)."""
    T = {"base": np.eye(4)}
    Tp = np.eye(4)
    Tp[:3, :3] = q["R"]
    Tp[:3, 3] = [q["x"], q["y"], q["z"]]
    T["platform"] = Tp
    for i, b in enumerate(G.betas()):
        Rb = np.eye(4)
        Rb[:3, :3] = kin.rot(0, 0, b)
        a = q["alpha"][i]
        # crank: rotate about the shaft (leg y axis through (RB, HS)) by -alpha (tip up for alpha > 0)
        Ry = np.eye(4)
        Ry[:3, :3] = kin.rot(0, -a, 0)
        Tc = np.eye(4)
        Tc[:3, 3] = [G.RB, 0, G.HS]
        Ti = np.eye(4)
        Ti[:3, 3] = [-G.RB, 0, -G.HS]
        T[f"crank{i}"] = Rb @ Tc @ Ry @ Ti
        # rod: pin at C, pointing at the ball centre, in the leg plane
        Rinv = Rb[:3, :3].T
        C = Rinv @ q["C"][i]
        Pb = Rinv @ q["P"][i]
        th = math.atan2(Pb[0] - C[0], Pb[2] - C[2])
        Tr = np.eye(4)
        Tr[:3, :3] = kin.rot(0, th, 0)
        Tr[:3, 3] = [C[0], 0, C[2]]
        T[f"rod{i}"] = Rb @ Tr
    return T


def to_mesh(shape, tol=0.08):
    p = os.path.join(tempfile.mkdtemp(), "m.stl")
    cq.exporters.export(shape, p, tolerance=tol, angularTolerance=0.15)
    return trimesh.load(p)


def shape_at(shape, T):
    m = cq.Matrix([list(map(float, T[r])) for r in range(3)])
    return cq.Workplane("XY").add(shape.val().transformGeometry(m) if hasattr(shape, "val") else shape.transformGeometry(m))


# ============================================================================= checks
EXPECTED = {("servo", "horn"), ("horn", "crank"), ("crank", "pin"), ("pin", "cap"), ("crank", "cap"),
            ("platform", "ring"), ("platform", "pb_lower_deck"), ("platform", "imubracket"),
            ("imubracket", "bno085"), ("imubracket", "imubolts"), ("platform", "imubolts"),
            ("base_plate", "servo"), ("base_plate", "handle"), ("base_plate", "strap")}


def kind(n):
    return n.split("_")[0] if not n.startswith("pb_") else n


FAILED = []


def checks(P, M):
    """Interference of every pair of groups that move against each other over the tilt sweep (platform attitude
    relative to the base = minus the hand tilt). Returns the worst overlap per pair (mm^3)."""
    groups = {}
    for n, (_, _, grp) in P.items():
        groups.setdefault(grp, []).append(n)
    # plan B: only its lowest parts can meet the legs / base
    skip = {n for n in P if n.startswith("pb_") and n not in ("pb_lower_deck", "pb_nucleo_f401re", "pb_pi5_stack")}
    worst = {}
    poses = [(0.0, 0.0)] + [(t, az) for t in (10.0, 15.0, 20.0) for az in range(0, 360, 30)]
    for tilt, az in poses:
        roll, pitch = math.radians(tilt) * math.cos(math.radians(az)), math.radians(tilt) * math.sin(math.radians(az))
        for dz in ((0.0,) if tilt else (-3.0, 0.0, 3.0)):
            q = kin.pose(G, roll, pitch, dz)
            T = frames(q)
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


def joint_lines():
    """Bolt axes of every fixed joint at home: (name, point on the axis (base frame, platform at home), parts)."""
    q0 = kin.pose(G, 0, 0)
    Tp = frames(q0)["platform"]
    out = []
    for i in range(3):
        Rb = kin.rot(0, 0, G.betas()[i])
        for k, (x, y) in enumerate(strap_holes()):
            out.append((f"strap_{i + 1}.{k}", Rb @ np.array([x, y, 0.0]), [f"strap_{i + 1}", "base_plate"]))
        b = ball_local(i)
        for k, s in enumerate((-1, 1)):
            p = np.array(b) + Rb @ np.array([0.0, s * RING_SCREW, 0.0])
            out.append((f"ring_{i + 1}.{k}", (Tp @ np.r_[p, 1.0])[:3], [f"ring_{i + 1}", "platform"]))
    for k, a in enumerate(HANDLE_ANGLES):
        Ra = kin.rot(0, 0, math.radians(a))
        for j, (rr, tt) in enumerate(HANDLE_SCREWS):
            out.append((f"handle_{k + 1}.{j}", Ra @ np.array([rr, tt, 0.0]), ["base_plate", f"handle_{k + 1}"]))
    for j, (x, y) in enumerate(DECK_SCREWS):
        out.append((f"deck.{j}", (Tp @ np.array([x, y, 0.0, 1.0]))[:3], ["platform", "pb_lower_deck"]))
    bx, by = BNO
    for j, (hx, hy) in enumerate(BNO_HOLES):
        out.append((f"bno.{j}", (Tp @ np.array([bx + hx, by + hy, 0.0, 1.0]))[:3], ["imubracket", "bno085"]))
    return out


def joint_stacks_x(P, M):
    """Bracket ear + platform wall along x (bolt horizontal): same 2.3 mm offset rays, per side."""
    T = frames(kin.pose(G, 0, 0))
    res = {}
    bx, by = BNO
    for s_ in (-1, 1):
        x0, x1 = wall_x_span(s_)
        xc = (x0 + x1) / 2 - s_ * (EAR_T + IMU_GAP) / 2
        tot = 0.0
        for off in ((2.3, 0), (-2.3, 0), (0, 2.3), (0, -2.3)):
            t = 0.0
            for n in ("platform", "imubracket"):
                m = M[n].copy().apply_transform(T["platform"])
                p = (T["platform"] @ np.array([bx - 200.0, by + off[0], IMU_JZ + off[1], 1.0]))[:3]
                d = T["platform"][:3, :3] @ np.array([1.0, 0, 0])
                loc, _, _ = m.ray.intersects_location(p[None], d[None])
                if not len(loc):
                    continue
                xs = np.sort((loc - p) @ d) - 200.0 + bx
                xs = xs[: len(xs) // 2 * 2]
                t += sum(b - a for a, b in zip(xs[0::2], xs[1::2]) if abs((a + b) / 2 - xc) < 6.0)
            tot = max(tot, t)
        res[f"imu.{'-x' if s_ < 0 else '+x'}"] = round(float(tot), 2)
    return res


def joint_stacks(P, M):
    """Material a bolt passes through, per joint: ray along z, 2.3 mm beside the axis (inside the head footprint,
    outside the clearance hole), summed over the joint's parts. Must stay <= JOINT_MAX."""
    T = frames(kin.pose(G, 0, 0))
    res = {}
    for name, p, parts in joint_lines():
        tot = 0.0
        for off in ((2.3, 0), (-2.3, 0), (0, 2.3), (0, -2.3)):
            t = 0.0
            for n in parts:
                m = M[n].copy().apply_transform(T[P[n][2]])
                o = np.array([[p[0] + off[0], p[1] + off[1], -200.0]])
                loc, _, _ = m.ray.intersects_location(o, np.array([[0, 0, 1.0]]))
                z = np.sort(loc[:, 2]) if len(loc) else np.array([])
                # keep only the hits within 15 mm of the joint height (other features of a big part do not count)
                z = z[: len(z) // 2 * 2]
                ins = [(z[k], z[k + 1]) for k in range(0, len(z), 2)]
                t += sum(b - a for a, b in ins if abs((a + b) / 2 - near_z(name, p)) < 8.0)
            tot = max(tot, t)
        res[name] = round(float(tot), 2)
    return res


def near_z(name, p):
    return JOINT_Z[name.split(".")[0].split("_")[0]](p)


JOINT_Z = {
    "strap": lambda p: SV_TOPZ,
    "handle": lambda p: -BASE_T,
    "ring": lambda p: G.z0(),
    "deck": lambda p: G.z0() + PT_Z[1],
    "bno": lambda p: G.z0() + IMU_BASE_Z[0],
}


# ============================================================================= export
def print_orient(name, shape):
    """Rotate a printed part into its print pose (flat face on the bed)."""
    if name.startswith("rod"):
        return shape                                       # stands up, eye on the bed
    if name.startswith("crank"):
        return shape.rotate((0, 0, 0), (1, 0, 0), -90)     # front face on the bed: horn + nut pockets open upward
    if name.startswith("cap"):
        return shape.rotate((0, 0, 0), (1, 0, 0), -90)     # flange (head face) on the bed, sleeve + key upward
    if name.startswith("strap"):
        return shape
    if name == "platform":
        return shape.rotate((0, 0, 0), (1, 0, 0), 180)     # plate top on the bed, bosses up
    if name.startswith("ring"):
        return shape                                       # deck face down: inner sphere narrows upward (<= 45 deg)
    return shape


def bed_fit(shape):
    bb = shape.val().BoundingBox()
    return round(bb.xlen, 1), round(bb.ylen, 1), round(bb.zlen, 1)


def main():
    if os.path.exists(PKG):
        shutil.rmtree(PKG)
    for d in ("01_CATIA/parts", "01_CATIA/reference", "02_PRINT", "03_DOCS"):
        os.makedirs(os.path.join(PKG, d), exist_ok=True)
    P = parts_local()
    q0 = kin.pose(G, 0, 0)
    T0 = frames(q0)
    # assembly STEP at home
    asm = cq.Assembly(name="stage2_v09")
    for n, (s, printed, grp) in P.items():
        placed = shape_at(s, T0[grp])
        asm.add(placed, name=n, color=cq.Color(0.85, 0.55, 0.2) if printed and not n.startswith("pb_") else cq.Color(0.6, 0.6, 0.65))
        sub = "parts" if printed else "reference"
        if not n.startswith("pb_") or n == "pb_lower_deck":
            cq.exporters.export(placed, os.path.join(PKG, "01_CATIA", sub, n + ".step"))
    asm.save(os.path.join(PKG, "01_CATIA", "stage2_v09_assembly.step"))
    # print STLs (one of each kind)
    rows = []
    once = {"crank_1": 3, "rod_1": 3, "ring_1": 3, "strap_1": 3, "handle_1": 2, "base_plate": 1, "platform": 1,
            "pb_lower_deck": 1, "imubracket": 1, "cap_1": 3}
    for n, cnt in once.items():
        s = P[n][0]
        if n.startswith("ring"):
            s = ring_local()
        if n.startswith("strap"):
            s = bar_leg()
        if n.startswith("handle"):
            s = handle(0.0)
        s = print_orient(n, s)
        bb = s.val().BoundingBox()
        s = s.translate((-bb.center.x, -bb.center.y, -bb.zmin))
        fn = {"crank_1": "S01_crank", "rod_1": "S02_rod", "ring_1": "S03_ring", "strap_1": "S04_strap",
              "handle_1": "S05_handle", "base_plate": "S06_base_plate", "platform": "S07_platform",
              "pb_lower_deck": "P02_lower_deck_s2", "imubracket": "S08_imu_bracket", "cap_1": "S09_pin_sleeve"}[n]
        cq.exporters.export(s, os.path.join(PKG, "02_PRINT", fn + ".stl"), tolerance=0.03, angularTolerance=0.1)
        sz = bed_fit(s)
        rows.append([fn, cnt, sz, all(a <= b for a, b in zip(sz, BED)), round(s.val().Volume() / 1000, 1)])
    with open(os.path.join(PKG, "02_PRINT", "print_list.csv"), "w", newline="", encoding="utf-8-sig") as f:
        w = csv.writer(f)
        w.writerow(["file", "qty", "size_mm", "fits_220x220x200", "volume_cm3"])
        w.writerows(rows)
    # meshes for checks / viewer (local frames)
    M = {n: to_mesh(s, 0.05 if n.startswith(("rod", "ring", "platform", "crank")) else 0.1) for n, (s, _, _) in P.items()}
    res = {"kin": json.load(open(os.path.join(HERE, "s2_kin.json"))), "print": rows}
    bad = [n for n, m in M.items() if not m.is_watertight]
    res["non_watertight"] = bad
    res["multi_solid"] = [n for n, (sh, pr, _) in P.items() if pr and len(sh.solids().vals()) != 1]   # printed part in pieces
    res["joint_stack_mm"] = {**joint_stacks(P, M), **joint_stacks_x(P, M)}
    res["joint_max_mm"] = JOINT_MAX
    res["joint_ok"] = all(v <= JOINT_MAX for v in res["joint_stack_mm"].values())
    res["interference"] = checks(P, M)
    res["failed_pairs"] = sorted(set(FAILED))
    res["unexpected"] = {k: v for k, v in res["interference"].items()
                         if not any({kind(k.split(" x ")[0]), kind(k.split(" x ")[1])} == set(e) for e in EXPECTED)}
    json.dump(res, open(os.path.join(PKG, "03_DOCS", "checks_s2v09.json"), "w"), indent=1, ensure_ascii=False, default=str)
    # meshes for the viewer
    out = os.path.join(HERE, "viewer_meshes")
    os.makedirs(out, exist_ok=True)
    meta = {}
    for n, m in M.items():
        m.export(os.path.join(out, n + ".stl"))
        meta[n] = {"group": P[n][2], "printed": P[n][1]}
    json.dump(meta, open(os.path.join(out, "meta.json"), "w"))
    shutil.make_archive(PKG, "zip", PKG)
    print(json.dumps({k: v for k, v in res.items() if k != "kin"}, indent=1, ensure_ascii=False, default=str))


if __name__ == "__main__":
    main()
