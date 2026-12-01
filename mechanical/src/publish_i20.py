"""Integrated v2.0 -> viewer/integrated_viewer_i20.html (needs integrated.py to have run)."""
import base64
import json
import os
import tempfile
from dataclasses import asdict

import trimesh

import s2_kin as kin

HERE = os.path.dirname(os.path.abspath(__file__))
VIEW = os.path.join(os.path.dirname(HERE), "viewer")
MD = os.path.join(HERE, "viewer_meshes_i")
meta = json.load(open(os.path.join(MD, "meta.json")))
scene = trimesh.Scene()
for name in meta:
    m = trimesh.load(os.path.join(MD, name + ".stl"))
    if len(m.faces) > 6000 and (name.startswith("g_") or name in ("housing", "lid")):
        try:
            m = m.simplify_quadric_decimation(face_count=6000 if name.startswith("g_") else 20000)
        except Exception:
            pass
    scene.add_geometry(m, node_name=name, geom_name=name)
glb = os.path.join(tempfile.mkdtemp(), "i.glb")
scene.export(glb)
res = json.load(open(os.path.join(os.path.dirname(HERE), "release", "integrated", "03_DOCS", "checks_i20.json")))
res["kin"] = json.load(open(os.path.join(HERE, "s2_kin.json")))
tpl = open(os.path.join(VIEW, "template_i20.html"), encoding="utf-8").read()
html = (tpl.replace("__GLB__", base64.b64encode(open(glb, "rb").read()).decode())
        .replace("__GEO__", json.dumps(asdict(kin.Geo())))
        .replace("__RES__", json.dumps(res, ensure_ascii=False, default=str)))
out = os.path.join(VIEW, "integrated_viewer_i20.html")
open(out, "w", encoding="utf-8").write(html)
print(out, os.path.getsize(out) // 1024, "KB")
