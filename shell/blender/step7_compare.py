"""Step 7: orthographic top / side / front views of the assembled parts with the reference STL's silhouette outline
overlaid (red), and the silhouette overlap scores of the assembly (top + base) against the reference
(ray-cast masks, 0.25 mm). Differences are split into regions so the intended ones (removed wheel / button,
straight skirt) are told apart from unintended gaps."""
import sys
sys.path.insert(0, "/home/etanpong/mouse-shell/shell/blender")
import importlib
import json

import bmesh
import bpy
import numpy as np
from mathutils import Euler, Vector

import lib
importlib.reload(lib)

top, base, ref = lib.obj("top"), lib.obj("base"), lib.obj("ref_overlay")
# assembly: both parts in one mesh object (no Boolean; for the masks)
lib.remove("assembly")
me = bpy.data.meshes.new("assembly")
bm = bmesh.new()
for o in (top, base):
    bm.from_mesh(o.data)
bm.to_mesh(me); bm.free()
asm = bpy.data.objects.new("assembly", me)
lib.collection("work").objects.link(asm)
asm.hide_set(True); asm.hide_render = True

rep = {"silhouettes": [lib.silhouette_compare(asm, ref, v, f"{lib.OUT}/step7_sil_{v}.png") for v in ("top", "side", "front")]}

# ------------------------------------------------------------------ screenshots with the reference overlaid
# (the 3D viewport's own screenshot needs the Blender window drawn on screen; it returned 1 x 1 images here, so the
# same orthographic views are rendered with Workbench and the reference's silhouette outline is drawn in red on the
# render's own pixel grid)
top.color = (0.72, 0.72, 0.76, 1); base.color = (0.2, 0.2, 0.22, 1)
shots = []
for v in ("top", "side", "front"):
    path = f"{lib.OUT}/step7_overlay_{v}.png"
    lib.overlay_render(path, v, [top, base], ref, size=900)
    shots.append(path)
rep["screenshots"] = shots
json.dump(rep, open(lib.HERE + "/step7_report.json", "w"), indent=1, default=float)
print(json.dumps(rep, indent=1, default=float))

# ------------------------------------------------------------------ where the differences are (side and top views)
regions = {}
for v, ax in (("side", "x"), ("top", "z")):
    k = {"x": 0, "y": 1, "z": 2}[ax]
    iu, iv = [q for q in range(3) if q != k]
    Pb = np.vstack([np.array([o.matrix_world @ Vector(c) for c in o.bound_box]) for o in (asm, ref)])
    lo_, hi_ = Pb.min(0) - 2, Pb.max(0) + 2
    u = np.arange(lo_[iu], hi_[iu], 0.25); w_ = np.arange(lo_[iv], hi_[iv], 0.25)
    A = lib._ray_mask(asm, ax, u, w_); Bm = lib._ray_mask(ref, ax, u, w_)
    U, Wv = np.meshgrid(u, w_, indexing="ij")
    px2 = 0.0625
    if v == "side":                                 # u = y, w = z
        zones = {"reference wheel + small button (removed)": (U > 15) & (U < 55) & (Wv > 30),
                 "skirt band z < 9 (straight skirt)": Wv < 9,
                 "nose / rear rounding (convex edges >= 3 mm)": ((U > 60) | (U < -58)) & (Wv >= 9)}
    else:                                           # u = x, w = y
        zones = {"skirt envelope (straight skirt)": np.ones_like(U, bool)}
    rest = np.ones_like(U, bool)
    out = {}
    for nm, z in zones.items():
        z = z & rest
        out[nm] = dict(ref_only_mm2=round(float((Bm & ~A & z).sum() * px2), 1), ours_only_mm2=round(float((A & ~Bm & z).sum() * px2), 1))
        rest &= ~z
    out["elsewhere"] = dict(ref_only_mm2=round(float((Bm & ~A & rest).sum() * px2), 1), ours_only_mm2=round(float((A & ~Bm & rest).sum() * px2), 1))
    regions[v] = out
rep["difference_regions"] = regions
json.dump(rep, open(lib.HERE + "/step7_report.json", "w"), indent=1, default=float)
print(json.dumps(regions, indent=1))
