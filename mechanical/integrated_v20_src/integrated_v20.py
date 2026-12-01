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
sys.path.insert(0, os.path.dirname(HERE))
os.environ["V092S_MODE"] = "L"

import cadquery as cq  # noqa: E402
import integrated as I  # noqa: E402
import deco_v20 as D  # noqa: E402

I.VER = "i20"
I.PKG = os.path.join(HERE, "integrated_v20_package")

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
    k = 0
    for sx in (-1, 1):
        for sy in (-1, 1):
            k += 1
            P[f"deco_fin_{k}"] = (corner_fin(sx, sy), True, "base")
    return P


I.parts_local = parts_local
I.EXPECTED = set(I.EXPECTED) | {("housing", "deco")}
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
