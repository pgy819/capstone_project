"""
deco_v20.py - decorative shells for the integrated v2.0 (user, 12-02): "watcher eye + alien + aiming turret".

All parts are separate prints that stick onto parts that are already printed (CA glue / double-sided tape), so the
mechanism, the screws and the checks of v1.4-I stay as they are. Rule: nothing may cost function -
  * camera field of view (102 x 67 deg) and the laser beam stay clear,
  * tilt range: the tilt-group shells stay inside |y| <= 15.5 (arms start at |y| 17), checked over tilt +-90 deg,
  * cables: the camera FPC exit under the camera (|y| <= 9) and the laser plugs (out the back of the roof) stay open,
  * weight on the tilt axis is reported (mass, static moment).

Frame: plan B gimbal frame (x forward along the optical axis, y = tilt axis, z up, platform top z = 0).

Parts
  D01 eye mask   (tilt)  almond plate around the lens behind the lens plane: iris ring with ribs, raised lid rims.
                          Its square pupil slips over the camera's 8.5 mm square lens block (no tabs, flat back).
  D02 scope      (tilt)  tube over the laser on the cradle roof, front bell with the beam opening, two turret knobs,
                          notches for the laser's cable ties; glued to the roof.
  D03 gun pod x2 (tilt)  short barrel under each cradle side wall (|y| 9.5..16, clear of the FPC), glued to the wall's
                          bottom edge. Muzzle 20 mm ahead of the axis: below the camera's view.
  D04 corner fin x4 (base) angular fins on the housing's rounded corners (in integrated_v20.py, housing frame).
"""
import math
import os

os.environ.setdefault("V092S_MODE", "L")
import cadquery as cq  # noqa: E402
import gimbal_v092s as V  # noqa: E402

g = V.g
ZA = g.H_TILT                     # tilt axis height (71.5 in the plan B frame)
LENS_X = 5.4                      # lens front
PUPIL_SQ = 8.8                    # square pupil: slips over the 8.5 square lens block (friction + a drop of glue)
PUPIL_R = 6.3                     # (corner of the lens block is r 6.0)
PLATE_X = (4.0, 5.2)              # eye plate (behind the lens front)
EYE_HW, EYE_HH = 13.3, 10.5       # almond half width (y, between the side walls 13.5) / half height (z)
WALL_Y = (12.2, 13.45)            # tabs glued to the side walls' inner faces (|y| 13.5); the walls' front discs (r 11) stay clear


def almond(hw, hh, x0, x1, zc=ZA):
    """Vesica (two-circle almond) prism along x, centred at (y 0, z zc)."""
    c = (hw * hw - hh * hh) / (2 * hh)
    r = hh + c
    up = g.cyl_x(r, x0, x1, zc - c, 0.0)
    dn = g.cyl_x(r, x0, x1, zc + c, 0.0)
    return up.intersect(dn)


def eye_mask():
    x0, x1 = PLATE_X
    m = almond(EYE_HW, EYE_HH, x0, x1)
    rim = almond(EYE_HW, EYE_HH, x1 - 0.01, x1 + 0.8).cut(almond(EYE_HW - 1.4, EYE_HH - 1.4, x1 - 1, x1 + 2))
    m = m.union(rim)
    iris = g.cyl_x(10.0, x1 - 0.01, x1 + 0.6, ZA, 0.0).cut(g.cyl_x(PUPIL_R + 0.8, x1 - 1, x1 + 2, ZA, 0.0))
    m = m.union(iris)
    for k in range(16):                                   # radial ribs
        a = 2 * math.pi * k / 16
        rib = g.box(x1 + 0.5, x1 + 1.0, -0.45, 0.45, PUPIL_R + 0.8, 9.6)
        rib = rib.rotate((0, 0, 0), (1, 0, 0), math.degrees(a)).translate((0, 0, ZA))
        m = m.union(rib)
    h = PUPIL_SQ / 2
    m = m.cut(g.box(x0 - 1, x1 + 3, -h, h, ZA - h, ZA + h))
    return m


SC_AX = V.lz_z()[2]               # laser axis height (95.9)
ROOF_TOP = V.lz_z()[0]            # 92.5
SC_R = (8.6, 10.6)                # scope tube inner / outer
SC_X = (-15.0, 6.0)               # tube; bell 6..9


def scope():
    ri, ro = SC_R
    x0, x1 = SC_X
    t = g.cyl_x(ro, x0, x1, SC_AX, 0.0).cut(g.cyl_x(ri, x0 - 1, x1 + 1, SC_AX, 0.0))
    t = t.cut(g.box(x0 - 1, V.LZ_FRONT + 0.5, -20, 20, SC_AX - 20, ROOF_TOP + 0.02))     # flat on the roof
    bell = (cq.Workplane("YZ").circle(ro).workplane(offset=1.4).circle(12.0).loft()           # 45 deg flare
            .union(cq.Workplane("YZ").workplane(offset=1.4).circle(12.0).extrude(1.6))
            .translate((x1 - 0.01, 0, SC_AX)).cut(g.cyl_x(4.0, x1 - 1, x1 + 4, SC_AX, 0.0)))
    bell = bell.cut(g.cyl_x(ri, x1 - 1, x1 + 1.5, SC_AX, 0.0))
    t = t.union(bell)
    t = t.union(g.cyl_x(ro + 0.8, x0, x0 + 2.0, SC_AX, 0.0).cut(g.cyl_x(ri, x0 - 1, x0 + 3, SC_AX, 0.0))
                .cut(g.box(x0 - 1, x0 + 3, -20, 20, SC_AX - 20, ROOF_TOP + 0.02)))     # eyepiece ring
    t = t.union(turret().translate((-4.0, 0, SC_AX + ro - 0.5)))                                # elevation turret
    t = t.union(turret().rotate((0, 0, 0), (1, 0, 0), -90).translate((-4.0, ri + 1.0, SC_AX + 1.5)))   # windage (y +)
    yt = V.LZ_PCB[1] / 2 + V.LZ_POCKET[1] + 1.8                                  # tie slots in the roof
    for xt in V.LZ_TIES:
        for s in (-1, 1):
            t = t.cut(g.box(xt - 1.9, xt + 1.9, s * yt - 3.0, s * yt + 3.0, ROOF_TOP - 1, ROOF_TOP + 2.5))
    return t


def turret():
    """Knob that prints without support when the scope stands on its eyepiece (x up): 45 deg chamfer on its -x side."""
    k = cq.Workplane("XZ").polyline([(-3.5, 0), (3.5, 0), (3.5, 4.0), (0.0, 4.0)]).close().extrude(3.0, both=True)
    return k


POD_Y = (9.5, 15.8)
BARREL = (3.0, -4.0, 20.0)        # radius, x from, x to
WALL_BOT = ZA - g.CRADLE_HALF_Z   # 53.5


def gun_pod(s):
    ya, yb = sorted((s * POD_Y[0], s * POD_Y[1]))
    yc = s * (POD_Y[0] + POD_Y[1]) / 2
    r, xa, xb = BARREL
    zc = WALL_BOT - 2.2 - r + 0.6
    p = g.box(-8.0, 2.0, ya, yb, WALL_BOT - 2.2, WALL_BOT)                     # glue pad under the wall
    p = p.union(g.cyl_x(r, xa, xb, zc, yc))
    ring = (cq.Workplane("YZ").circle(r).workplane(offset=0.7).circle(r + 0.7).loft()             # 45 deg flare
            .union(cq.Workplane("YZ").workplane(offset=0.7).circle(r + 0.7).extrude(2.3))
            .translate((xb - 3.0, yc, zc)))
    p = p.union(ring)                                                            # muzzle ring
    p = p.cut(g.cyl_x(1.4, xb - 6.0, xb + 1, zc, yc))                           # bore
    return p


def tilt_deco():
    return {"deco_eye": eye_mask(), "deco_scope": scope(), "deco_pod_1": gun_pod(1), "deco_pod_2": gun_pod(-1)}


def to_print(n, s):
    """Print pose for the tilt shells: eye back face down; scope on its eyepiece; pods muzzle up (all: +x -> +z)."""
    return s.rotate((0, 0, 0), (0, 1, 0), -90)


PRINT = {  # name: (file, title, how)
    "deco_eye": ("D01_eye_mask", "눈 가면 (홍채 + 눈꺼풀)", "평평한 뒷면이 바닥"),
    "deco_scope": ("D02_scope", "조준 스코프 덮개", "세워서, 접안 링이 바닥"),
    "deco_pod_1": ("D03_gun_pod", "포신 (같은 모양 2개)", "세워서, 포구가 위"),
}
