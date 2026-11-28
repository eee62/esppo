"""Step 8 (part 1): prepare the export meshes. The full top (`top`, ~1.45M triangles, ~72 MB as binary STL) is kept
as `top_full` and a copy decimated to under MAX_FACES (binary STL < 50 MB) becomes `top`; the base stays as built.
step6_checks.py is then rerun on these exact meshes, and step8_write.py writes and re-imports the STLs."""
import sys
sys.path.insert(0, "/home/etanpong/mouse-shell/shell/blender")
import importlib
import json

import bmesh
import bpy

import lib
importlib.reload(lib)

MAX_FACES = 900_000                     # 84 + 50 * 900k bytes = 45 MB
rep = {}
t = lib.obj("top")
if lib.obj("top_full") is None:
    t.name = t.data.name = "top_full"
    full = t
else:
    full = lib.obj("top_full")
    lib.remove("top")
full.hide_set(True)
d = full.copy(); d.data = full.data.copy(); d.name = d.data.name = "top"
lib.collection("work").objects.link(d)
d.hide_set(False)
n0 = len(full.data.polygons)
if n0 > MAX_FACES:
    m = d.modifiers.new("dec", "DECIMATE")
    m.decimate_type = "COLLAPSE"
    m.ratio = MAX_FACES / n0 * 0.98
    m.use_collapse_triangulate = True
    lib.apply_mods(d)
bm = bmesh.new(); bm.from_mesh(d.data)
bmesh.ops.triangulate(bm, faces=[f for f in bm.faces if len(f.verts) > 3])
bmesh.ops.recalc_face_normals(bm, faces=bm.faces)
bm.to_mesh(d.data); bm.free()
rep["top_full"] = lib.topo(full)
rep["top"] = lib.topo(d)
rep["top"]["deviation_from_full"] = lib.surface_deviation(d, full, n=60000)
rep["base"] = lib.topo(lib.obj("base"))
json.dump(rep, open(lib.HERE + "/step8_report.json", "w"), indent=1, default=float)
print(json.dumps(rep, indent=1, default=float))
