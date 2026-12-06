"""
integrated_v20.py - Stage 1 + 2 integrated v2.0 (user, 12-02): v1.4-I + decorative shells
"watcher eye + alien + aiming turret". Mechanism, screws and every v1.4-I check stay as they are; the shells are
separate prints that are glued / slipped onto parts that are already printed.

  D01 eye mask  (tilt)  square pupil slips over the camera's lens block; iris ring + ribs, almond lid rims
  D02 scope     (tilt)  over the laser on the cradle roof (glued), beam opening in the front bell, 2 turret knobs
  D03 gun pod x2 (tilt) short barrel under each cradle side wall, clear of the camera FPC (|y| <= 9)
  D04 corner fin x4 (base) angular fins on the housing's rounded corners (glued), print in the accent colour

Tilt shells: deco_v20.py (gimbal frame); checked there for tilt +-90 sweep, field of view and mass.
Run: python integrated_v20.py
"""
import json
import math
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
os.environ["V092S_MODE"] = "L"

import cadquery as cq  # noqa: E402
import integrated as I  # noqa: E402
import deco_v20 as D  # noqa: E402

# v2.0c (user, 12-03): crank pin still worked loose - the only nut sat on PLA (crank pocket floor), so once the
# PLA crept the preload was gone and nothing held the screw. Now a jam nut: M3 x 16, the first nut sits in a
# shallower pocket (1.8, stands 0.6 proud of the arm back), a second nut is run down onto it and the two are locked
# against each other - steel on steel, so the lock does not depend on the PLA clamp.
S = I.S
S.PIN_SCREW_L = 16.0
S.PIN_NUT_DEPTH = 1.8
S.PIN_NUT_Y = (S.TIP_Y0, S.TIP_Y0 + S.PIN_NUT_DEPTH)
JAM_GAP = 0.0


def pin_leg0():
    """M3 x 16 (head on the flange) + nut on the pocket floor + jam nut locked onto it behind the arm."""
    x, z = S.G.RB + S.G.A, S.G.HS
    g = S.g
    y_head = S.PIN_HEAD_Y
    s = S.cyl_y(2.75, y_head, y_head + 3.0, x, z).union(S.cyl_y(1.5, y_head - S.PIN_SCREW_L, y_head, x, z))
    n1 = S.PIN_NUT_Y[1] - g.NUT_H
    s = s.union(S.hex_y(g.NUT_AF, n1, S.PIN_NUT_Y[1], x, z))
    return s.union(S.hex_y(g.NUT_AF, n1 - JAM_GAP - g.NUT_H, n1 - JAM_GAP, x, z))


S.pin_leg0 = pin_leg0

# v2.0d (user, 12-04): the H02 servo cradles did not fit the real case width/depth (height was fine). The Stage 1
# tilt channel fitted best (0.25 clearance on a datum wall). Now each cradle has two datums - the inner side wall
# (0.25, like Stage 1) and the shaft-face lips - and a generous gap (1.5) on the outer side and at the back, closed
# by M3 x 8 push screws: two through the outer wall, two through the back posts. Each screw runs in a nut held by a
# hex collar on the outside face, so turning it pushes the case onto the datums whatever its real size
# (about -0.8 .. +1.7 mm per direction). Height and the top strap stay as they were.
CL_IN, CL_OUT, CL_BACK = 0.25, 1.5, 1.5
PUSH_Z = 22.0                         # side push screws: case mid height (case stands 0 .. 45.2)
PUSH_Z_BACK = 11.0                    # back push screws: under the servo connectors / plugs (z 19 .. 26)
PUSH_POST = 7.0                       # back corner posts (were 4) so the screws land on the flat back face
PUSH_SCREW_L = 8.0


def _cr():
    g = S.g
    r0 = S.SV_R0 - CL_IN
    r1 = S.SV_R1 + CL_OUT
    y0 = -g.SV_H - CL_BACK
    return r0, r1, y0


def _push_axes():
    """[(point on the outer face, outward unit vector)] in the leg frame."""
    r0, r1, y0 = _cr()
    t = S.WALL
    ys_f, ys_b = -4.6, y0 + 3.0
    side = [((r1 + t, y, PUSH_Z), (1, 0, 0)) for y in (ys_f, ys_b)]
    back = [((x, y0 - t, PUSH_Z_BACK), (0, -1, 0)) for x in (r0 + 3.2, r1 - 4.5)]
    return side + back


def _along(o, d, a, b, r):
    """Cylinder radius r on the axis o + s*d, s in [a, b] (s > 0 = outward)."""
    (ox, oy, oz), (dx, dy, _) = o, d
    if dx:
        return S.g.cyl_x(r, *sorted((ox + dx * a, ox + dx * b)), oz, oy)
    return S.cyl_y(r, *sorted((oy + dy * a, oy + dy * b)), ox, oz)


def _hex_along(o, d, af, a, b):
    (ox, oy, oz), (dx, dy, _) = o, d
    h = S.g.hex_z(af, 0, b - a, 0, 0, rot=0)          # vertex along x in the local frame -> point down after turn
    if dx:
        h = h.rotate((0, 0, 0), (0, 1, 0), 90 if dx > 0 else -90)
        h = h.translate((ox + dx * a, oy, oz))
    else:
        h = h.rotate((0, 0, 0), (0, 0, 1), 90).rotate((0, 0, 0), (1, 0, 0), 90 if dy < 0 else -90)
        h = h.translate((ox, oy + dy * a, oz))
    return h


def cradle_leg():
    g = S.g
    r0, r1, y0 = _cr()
    t, z1 = S.WALL, S.SV_TOPZ
    k = S.box(r0 - t, r0, y0 - t, 0, 0, z1).union(S.box(r1, r1 + t, y0 - t, 0, 0, z1))
    i = g.SV_CAP_INSET
    k = k.union(S.box(r0, S.SV_R0 + i - CL_IN, -g.SV_CAP_H, 0, 0, z1))           # lips = front datum
    k = k.union(S.box(S.SV_R1 - i + 0.3, r1, -g.SV_CAP_H, 0, 0, z1))
    pw = PUSH_POST
    back = S.box(r0 - t, r0 + pw, y0 - t, y0, 0, z1).union(S.box(r1 - pw, r1 + t, y0 - t, y0, 0, z1))
    back = back.union(S.box(r0 - t, r1 + t, y0 - t, y0, 0, S.CRADLE_SILL))
    k = k.union(back)
    ya, yb = y0 + 6.5, -g.SV_CAP_H - 6.0           # window narrowed: solid strips for the side screws
    hw = (yb - ya) / 2
    z_a, z_b = S.CRADLE_SILL + 1.0, S.CRADLE_WIN_TOP - hw
    win = (cq.Workplane("YZ").polyline([(ya, z_a), (yb, z_a), (yb, z_b), ((ya + yb) / 2, z_b + hw), (ya, z_b)]).close()
           .extrude(r1 + t + 2 - (r0 - t - 2)).translate((r0 - t - 1, 0, 0)))
    k = k.cut(win)
    # push screws: hex collar (nut seat) on the outside face, clearance hole through the wall
    af = g.NUT_POCKET_AF
    for o, d in _push_axes():
        ring = _hex_along(o, d, af + 2.4, 0, 2.0).cut(_hex_along(o, d, af, -1, 3.0))
        k = k.union(ring).cut(_along(o, d, -t - 1, 3.0, 1.7))
    ze = z1 - S.STRAP_PRELOAD
    for xw, xt in ((r0 - t, r0 - t - S.EAR_L), (r1 + t, r1 + t + S.EAR_L)):
        e = S.box(min(xw, xt), max(xw, xt), S.BAR_SCREW_Y - S.EAR_W / 2, S.BAR_SCREW_Y + S.EAR_W / 2, ze - S.EAR_T, ze)
        e = e.union(S.ribs_x(xw, xt, (S.BAR_SCREW_Y - S.EAR_W / 2, S.BAR_SCREW_Y + S.EAR_W / 2 - S.RIB_T), ze - S.EAR_T))
        xh = (xw + xt) / 2 + (1.0 if xt > xw else -1.0)
        e = e.union(S.nut_cradle(xh, S.BAR_SCREW_Y, ze - S.EAR_T, up=False))
        k = k.union(e.cut(S.cyl_z(1.7, ze - 20, ze + 1, xh, S.BAR_SCREW_Y)))
    return k


def strap_holes():
    r0, r1, _ = _cr()
    t = S.WALL
    return [(r0 - t - S.EAR_L / 2 - 1.0, S.BAR_SCREW_Y), (r1 + t + S.EAR_L / 2 + 1.0, S.BAR_SCREW_Y)]


def bar_leg():
    r0, r1, _ = _cr()
    t = S.WALL
    a, b = r0 - t - S.EAR_L, r1 + t + S.EAR_L
    z0 = S.SV_TOPZ
    bar = S.box(a, b, S.BAR_SCREW_Y - S.EAR_W / 2, S.BAR_SCREW_Y + S.EAR_W / 2, z0, z0 + S.EAR_T).edges("|Z").fillet(2.0)
    bar = bar.union(S.box(r0, r1, S.BAR_Y[0], S.BAR_Y[1], z0, z0 + S.BAR_T).edges("|Z").fillet(2.0))
    for x, y in strap_holes():
        bar = bar.cut(S.cyl_z(1.7, z0 - 1, z0 + 10, x, y))
    return bar


def push_screws_leg():
    """Reference: M3 x 8 + nut per push screw, tip touching a nominal case (sitting on the datums)."""
    g = S.g
    out = None
    r0, r1, y0 = _cr()
    for o, d in _push_axes():
        dx, dy, _ = d
        gap = CL_OUT if dx else CL_BACK        # tip on the nominal case faces
        tip = -(S.WALL + gap) + 0.1                         # 0.1 short of the case (modelled contact)
        sc = _along(o, d, tip, tip + PUSH_SCREW_L, 1.5).union(_along(o, d, tip + PUSH_SCREW_L, tip + PUSH_SCREW_L + 3.0, 2.75))
        nut = _hex_along(o, d, g.NUT_AF, 0.0, g.NUT_H)
        sc = sc.union(nut)
        out = sc if out is None else out.union(sc)
    return out


S.cradle_leg, S.strap_holes, S.bar_leg = cradle_leg, strap_holes, bar_leg
S.SV_CLR = CL_BACK            # lid servo-cable hole follows the back face

I.VER = "i20"
I.PKG = os.path.join(os.path.dirname(HERE), "release", "full_5axis")

FIN_OUT, FIN_TOP_OUT = 13.0, 6.0      # fin reach past the corner arc at the bottom / top
FIN_ARC = (22.0, 68.0)                # arc span (deg, from the x axis) the fin covers on each corner


def corner_fin(sx, sy):
    hb = I.housing().val().BoundingBox()
    z0, z1 = hb.zmin, hb.zmax - 6.0
    cx, cy = sx * (I.HX - I.H_R), sy * (I.HY - I.H_R)

    def poly(reach):
        a0, a1 = FIN_ARC
        r_in = I.H_R - 1.5
        p = [(r_in * math.cos(math.radians(a0)), r_in * math.sin(math.radians(a0))),
             ((I.H_R + reach * 0.35) * math.cos(math.radians(a0)), (I.H_R + reach * 0.35) * math.sin(math.radians(a0))),
             ((I.H_R + reach) * math.cos(math.radians(45)), (I.H_R + reach) * math.sin(math.radians(45))),
             ((I.H_R + reach * 0.35) * math.cos(math.radians(a1)), (I.H_R + reach * 0.35) * math.sin(math.radians(a1))),
             (r_in * math.cos(math.radians(a1)), r_in * math.sin(math.radians(a1)))]
        return [(cx + sx * x, cy + sy * y) for x, y in p]

    f = (cq.Workplane("XY").workplane(offset=z0).polyline(poly(FIN_OUT)).close()
         .workplane(offset=z1 - z0).polyline(poly(FIN_TOP_OUT)).close().loft())
    hull = I.hull_outline(z0 - 1, z1 + 1)
    return f.cut(hull)


_parts_local = I.parts_local


def parts_local():
    P = _parts_local()
    for n, s in D.tilt_deco().items():
        P["g_" + n] = (I.gim(s), True, "platform")
    for i in range(3):
        P[f"pushscrew_{i + 1}"] = (I.to_leg(push_screws_leg(), i), False, "base")
    k = 0
    for sx in (-1, 1):
        for sy in (-1, 1):
            k += 1
            P[f"deco_fin_{k}"] = (corner_fin(sx, sy), True, "base")
    return P


I.parts_local = parts_local
I.EXPECTED = set(I.EXPECTED) | {("housing", "deco"), ("lid", "pushscrew")}
I.PRINT_NAMES.update({"g_deco_eye": "D01_eye_mask", "g_deco_scope": "D02_scope", "g_deco_pod_1": "D03_gun_pod",
                      "deco_fin_1": "D04_corner_fin"})
I.PRINT_QTY.update({"g_deco_eye": 1, "g_deco_scope": 1, "g_deco_pod_1": 2, "deco_fin_1": 4})

_print_orient = I.print_orient
_local = {"g_deco_eye": D.eye_mask, "g_deco_scope": D.scope, "g_deco_pod_1": lambda: D.gun_pod(1)}


def print_orient(n, s):
    if n in _local:
        return D.to_print(n, _local[n]())
    if n.startswith("deco_fin"):
        return s
    return _print_orient(n, s)


I.print_orient = print_orient

if __name__ == "__main__":
    I.main()
    import shutil
    for a, b in (("03_DOCS/checks_i14.json", "03_DOCS/checks_i20.json"),
                 ("01_CATIA/integrated_v14_assembly.step", "01_CATIA/integrated_v20_assembly.step")):
        if os.path.exists(os.path.join(I.PKG, a)):
            os.replace(os.path.join(I.PKG, a), os.path.join(I.PKG, b))
    shutil.make_archive(I.PKG, "zip", I.PKG)
