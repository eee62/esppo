"""Step 3 check: renders, silhouettes and deviation of the final outer surface (narrow bowl, 0.5 mm bottom edge),
and the measured edge radii: the bottom edge (side profile at several angles) and the bowl rim (sections across)."""
import sys
sys.path.insert(0, "/home/etanpong/mouse-shell/shell/blender")
import importlib
import json
import numpy as np
from mathutils import Vector
from mathutils.bvhtree import BVHTree
import bpy
import lib
importlib.reload(lib)
o, r = lib.obj("outer_clean"), lib.obj("ref_overlay")
o.color = (0.72, 0.72, 0.76, 1)
w = lib.obj("int_wheel")
for v in ("top", "side", "side_r", "front", "rear", "iso", "iso_r", "bottom"):
    lib.render(f"{lib.OUT}/step3_{v}.png", v, [o, w], size=1000)
lib.render(f"{lib.OUT}/step3_bowl.png", "iso", [o, w], size=900, center=(0, 20, 38), extent=45)
lib.VIEWS["low"] = ((-1, 0.3, 0.05), (0, 0, 1))
lib.render(f"{lib.OUT}/step3_bottom_edge.png", "low", [o], size=900, center=(-42, 0, 3), extent=14)
rep = json.load(open(lib.HERE + "/step2_report.json")) if False else {}
rep["silhouettes"] = [lib.silhouette_compare(o, r, v, f"{lib.OUT}/step3_sil_{v}.png") for v in ("top", "side", "front")]
bvh = BVHTree.FromObject(o, bpy.context.evaluated_depsgraph_get())


def radius_from_profile(P):
    """Circle fit (least squares) to 2D points."""
    A = np.column_stack([2 * P[:, 0], 2 * P[:, 1], np.ones(len(P))])
    b = (P ** 2).sum(1)
    cx, cy, c = np.linalg.lstsq(A, b, rcond=None)[0]
    return float(np.sqrt(c + cx * cx + cy * cy))


# bottom edge: horizontal rays inward at z 0.02 .. 0.5 along several plan directions from outside
C = np.array([0.45, 2.8])
bot = []
for a in np.radians(np.arange(0, 360, 30)):
    d = Vector((-np.cos(a), -np.sin(a), 0))
    pts = []
    for z in np.linspace(0.02, 0.48, 12):
        h = bvh.ray_cast(Vector((C[0] + 90 * np.cos(a), C[1] + 90 * np.sin(a), z)), d, 200)
        if h[0] is not None:
            pts.append(((h[0].xy - Vector(C)).length, z))
    pts = np.array(pts)
    bot.append(dict(angle_deg=int(round(np.degrees(a))), inset_at_z0p02=round(float(pts[:, 0].max() - pts[0, 0]), 3),
                    radius_fit=round(radius_from_profile(np.column_stack([pts[:, 0], pts[:, 1]])), 3)))
rep["bottom_edge"] = bot
# bowl rim: section across x at the wheel y; the rim is where the surface slope changes most; fit the round there
wy = 20.25
xs = np.arange(5.0, 18.0, 0.05)
for sgn, nm in ((1, "right"), (-1, "left")):
    z = np.array([bvh.ray_cast(Vector((sgn * x, wy, 80)), Vector((0, 0, -1)))[0].z for x in xs])
    dz = np.gradient(z, xs); d2 = np.gradient(dz, xs)
    k = int(np.argmin(d2))                           # most convex point = rim
    m = (xs > xs[k] - 1.2) & (xs < xs[k] + 1.2)
    rep[f"bowl_rim_{nm}"] = dict(rim_x=round(float(sgn * xs[k]), 2), rim_z=round(float(z[k]), 2),
                                  min_radius_curvature=round(float(1 / abs(d2[k]) * (1 + dz[k] ** 2) ** 1.5), 2),
                                  radius_fit_2p4mm=round(radius_from_profile(np.column_stack([xs[m], z[m]])), 2))
rep["deviation_all"] = lib.surface_deviation(o, r)
json.dump(rep, open(lib.HERE + "/step3_report.json", "w"), indent=1, default=float)
print(json.dumps(rep, indent=1, default=float))
