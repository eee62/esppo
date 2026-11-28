"""Step 4: the wall. The cleaned outer surface (outer_clean) is decimated to ~DEC_FACES, then
  - wall: the surface above z = CUT_Z (an open surface, bottom ring at CUT_Z) with a Solidify modifier, WALL inward,
    even thickness, high-quality normals, rim filled (the 0.5 mm bottom edge round is below CUT_Z: offsetting it
    1.5 mm inward would fold the inner surface there);
  - floor: the cleaned solid below z = FLOOR (bisected and capped), the 0.5 mm bottom-edge round included;
  - internal webs (WEB thick): ribs under the cell, and stops at the cell's ends and sides;
all joined with Boolean unions (Manifold solver). Result: `shell_solid` (one closed solid, not split yet).
Checks: watertight; wall thickness along the inward normal from every outer-surface vertex, and as the nearest
distance from every inner-surface vertex to the outer surface; web thickness by rays across each web; clearance of
the cell, board and tallest component to the shell."""
import sys
sys.path.insert(0, "/home/etanpong/mouse-shell/shell/blender")
import importlib
import json
import time

import bmesh
import bpy
import numpy as np
from mathutils import Vector
from mathutils.bvhtree import BVHTree

import lib
importlib.reload(lib)

DEC_FACES = 400_000
WALL = 1.5
FLOOR = 1.5
CUT_Z = 0.6
WEB = 1.5              # >= 1.2 (JLC3DP)
EMB = 0.5              # webs sunk into the floor / wall

t0 = time.time()
I = lib.internals()
rep = {}
src = lib.obj("outer_clean")

# ------------------------------------------------------------------ decimate
lib.remove("outer_dec")
dec = src.copy(); dec.data = src.data.copy(); dec.name = dec.data.name = "outer_dec"
lib.collection("work").objects.link(dec)
m = dec.modifiers.new("dec", "DECIMATE")
m.decimate_type = "COLLAPSE"
m.ratio = DEC_FACES / len(src.data.polygons)
m.use_collapse_triangulate = True
lib.apply_mods(dec)
rep["outer_dec"] = lib.topo(dec)
dv = lib.surface_deviation(dec, src, n=40000)
rep["outer_dec"]["deviation_from_clean"] = dv


def bisect(o, z, keep_above, cap):
    bm = bmesh.new(); bm.from_mesh(o.data)
    bmesh.ops.bisect_plane(bm, geom=bm.verts[:] + bm.edges[:] + bm.faces[:], dist=1e-6, plane_co=(0, 0, z),
                           plane_no=(0, 0, 1), clear_inner=keep_above, clear_outer=not keep_above)
    if cap:
        bmesh.ops.holes_fill(bm, edges=[e for e in bm.edges if e.is_boundary], sides=0)
        bmesh.ops.triangulate(bm, faces=[f for f in bm.faces if len(f.verts) > 3])
    bmesh.ops.recalc_face_normals(bm, faces=bm.faces)
    bm.to_mesh(o.data); bm.free(); o.data.update()
    return o


def dup(o, name, coll="work"):
    lib.remove(name)
    c = o.copy(); c.data = o.data.copy(); c.name = c.data.name = name
    lib.collection(coll).objects.link(c)
    return c


# ------------------------------------------------------------------ wall: Solidify on the surface above CUT_Z
wall = bisect(dup(dec, "wall_open"), CUT_Z, keep_above=True, cap=False)
# outward normals (the bisect leaves an open surface: recalc keeps them consistent; check the sign by volume of the
# closed source)
sm = wall.modifiers.new("solid", "SOLIDIFY")
sm.solidify_mode = "EXTRUDE"
sm.thickness = WALL
sm.offset = -1.0                 # all of the thickness on the inside of the (outward-facing) surface
sm.use_even_offset = True
sm.use_quality_normals = True
sm.use_rim = True
sm.use_flip_normals = False
lib.apply_mods(wall)
rep["wall"] = lib.topo(wall)
if rep["wall"]["volume_mm3"] < 0:          # surface normals were inward: flip the whole solid
    bm = bmesh.new(); bm.from_mesh(wall.data); bmesh.ops.reverse_faces(bm, faces=bm.faces); bm.to_mesh(wall.data); bm.free()
    rep["wall"] = lib.topo(wall)
print(f"wall {time.time() - t0:.0f} s", rep["wall"], flush=True)

# ------------------------------------------------------------------ floor slab (cleaned solid below FLOOR)
floor = bisect(dup(dec, "floor_slab"), FLOOR, keep_above=False, cap=True)
rep["floor"] = lib.topo(floor)

# ------------------------------------------------------------------ internal webs
x0, x1, y0, y1, z0, z1 = I["battery"]["box"]
webs = {}
for k, yy in enumerate((-40.0, -15.0, 10.0, 35.0)):              # ribs under the cell: floor top -> cell bottom
    webs[f"rib_{k}"] = [x0 + 2, x1 - 2, yy - WEB / 2, yy + WEB / 2, FLOOR - EMB, z0]
cl = I["battery"].get("clear", 1.0)
webs["stop_front"] = [-10, 10, y1 + cl, y1 + cl + WEB, FLOOR - EMB, z0 + 2.5]
webs["stop_rear"] = [-10, 10, y0 - cl - WEB, y0 - cl, FLOOR - EMB, z0 + 2.5]
webs["stop_left"] = [x0 - cl - WEB, x0 - cl, -10, 10, FLOOR - EMB, z0 + 2.5]
webs["stop_right"] = [x1 + cl, x1 + cl + WEB, -10, 10, FLOOR - EMB, z0 + 2.5]
web_objs = [lib.box_obj("web_" + k, b, "tools") for k, b in webs.items()]
rep["webs_built"] = {k: dict(box=b, thickness=WEB) for k, b in webs.items()}

# ------------------------------------------------------------------ join (Manifold boolean)
solver = "MANIFOLD" if "MANIFOLD" in [e.identifier for e in bpy.types.BooleanModifier.bl_rna.properties["solver"].enum_items] else "EXACT"
rep["boolean_solver"] = solver
shell = dup(wall, "shell_solid")
for t in [floor] + web_objs:
    lib.boolean(shell, t, "UNION", solver)
rep["shell_solid"] = lib.topo(shell)
print(f"joined {time.time() - t0:.0f} s", rep["shell_solid"], flush=True)
for o in [wall, floor] + web_objs:
    o.hide_set(True); o.hide_render = True

# ------------------------------------------------------------------ checks
dg = bpy.context.evaluated_depsgraph_get()
bvh_s = BVHTree.FromObject(shell, dg)
bvh_o = BVHTree.FromObject(dec, dg)
# (a) along the inward normal from every outer-surface vertex above the floor
me = dec.data
V = lib.verts(dec)
N = np.empty(len(me.vertices) * 3); me.vertices.foreach_get("normal", N); N = N.reshape(-1, 3)
keep = V[:, 2] > FLOOR + 0.5
ray = np.full(len(V), np.nan)
for i in np.flatnonzero(keep):
    p = Vector(V[i]); n = Vector(N[i])
    h = bvh_s.ray_cast(p - n * 0.005, -n, 10.0)
    if h[0] is not None:
        ray[i] = (h[0] - p).length
r = ray[np.isfinite(ray)]
imin = int(np.nanargmin(ray))
# (b) nearest outer-surface distance from every inner-surface vertex of the wall (the second shell of wall_open)
Wv = lib.verts(wall)
inner = []
for p in Wv[Wv[:, 2] > FLOOR + 0.5]:
    co, n_, _, d = bvh_o.find_nearest(Vector(p))
    if d > 0.2:                                   # skip the outer-shell vertices themselves (d ~ 0)
        inner.append((d, p))
d_in = np.array([a for a, _ in inner])
jmin = int(np.argmin(d_in))
rep["wall_check"] = dict(
    along_normal=dict(samples=int(len(r)), min=round(float(r.min()), 3), at=np.round(V[imin], 2).tolist(),
                      p01=round(float(np.percentile(r, 1)), 3), median=round(float(np.median(r)), 3),
                      below_1p5=int((r < 1.5 - 0.005).sum()), below_1p45=int((r < 1.45).sum())),
    nearest_inner_to_outer=dict(samples=int(len(d_in)), min=round(float(d_in.min()), 3),
                                at=np.round(inner[jmin][1], 2).tolist(), p01=round(float(np.percentile(d_in, 1)), 3),
                                median=round(float(np.median(d_in)), 3), below_1p5=int((d_in < 1.5 - 0.005).sum())),
    floor=dict())
# floor thickness: rays up from the bottom on a 2 mm grid inside the footprint
fl = []
for x in np.arange(-40, 41, 2.0):
    for y in np.arange(-60, 70, 2.0):
        h0 = bvh_s.ray_cast(Vector((x, y, -1.0)), Vector((0, 0, 1)), 5.0)
        if h0[0] is not None and abs(h0[0].z) < 1e-3:
            h1 = bvh_s.ray_cast(h0[0] + Vector((0, 0, 1e-3)), Vector((0, 0, 1)), 20.0)
            if h1[0] is not None:
                fl.append(h1[0].z)
fl = np.array(fl)
rep["wall_check"]["floor"] = dict(samples=int(len(fl)), min=round(float(fl.min()), 3), max=round(float(np.percentile(fl, 50)), 3))
# web thickness: rays across each web at its mid-height
wt = {}
for k, (a0, a1, b0, b1, c0, c1) in webs.items():
    zc = (max(c0, FLOOR) + c1) / 2
    if (a1 - a0) > (b1 - b0):        # thin in y
        p, d = Vector(((a0 + a1) / 2, b0 - 1.0, zc)), Vector((0, 1, 0))
    else:
        p, d = Vector((a0 - 1.0, (b0 + b1) / 2, zc)), Vector((1, 0, 0))
    h0 = bvh_s.ray_cast(p, d, 3.0)
    h1 = bvh_s.ray_cast(h0[0] + d * 1e-3, d, 5.0) if h0[0] is not None else (None,)
    wt[k] = round(float((h1[0] - h0[0]).length), 3) if h1[0] is not None else None
rep["web_check"] = dict(thickness=wt, min=min(v for v in wt.values() if v is not None), limit=1.2)


# clearance of internals to the shell (BVH nearest + inside test by ray parity)
def inside(p):
    cnt, q = 0, Vector(p)
    for _ in range(40):
        h = bvh_s.ray_cast(q, Vector((0.0123, 0.0071, 1.0)).normalized(), 200.0)
        if h[0] is None:
            break
        cnt += 1
        q = h[0] + Vector((0.0123, 0.0071, 1.0)).normalized() * 1e-4
    return cnt % 2 == 1


def box_samples(b, step=1.0):
    x0_, x1_, y0_, y1_, z0_, z1_ = b
    g = lambda a, c: np.unique(np.append(np.arange(a, c, step), c))
    P = []
    for X in (x0_, x1_):
        Y, Z = np.meshgrid(g(y0_, y1_), g(z0_, z1_)); P.append(np.column_stack([np.full(Y.size, X), Y.ravel(), Z.ravel()]))
    for Y_ in (y0_, y1_):
        X, Z = np.meshgrid(g(x0_, x1_), g(z0_, z1_)); P.append(np.column_stack([X.ravel(), np.full(X.size, Y_), Z.ravel()]))
    for Z_ in (z0_, z1_):
        X, Y = np.meshgrid(g(x0_, x1_), g(y0_, y1_)); P.append(np.column_stack([X.ravel(), Y.ravel(), np.full(X.size, Z_)]))
    return np.vstack(P)


clr = {}
for nm, b in (("battery", I["battery"]["box"]), ("board", I["board"]["box"]), ("tallest_J3", I["tallest"]["box"])):
    P = box_samples(b)
    d = np.array([bvh_s.find_nearest(Vector(p))[3] for p in P])
    i = int(np.argmin(d))
    bad = sum(inside(p) for p in P[d < 0.05])         # points inside the shell material (overlap)
    clr[nm] = dict(min_clearance=round(float(d.min()), 3), at=np.round(P[i], 2).tolist(), points_in_material=int(bad),
                   samples=int(len(P)))
rep["clearance"] = clr
rep["time_s"] = round(time.time() - t0, 1)
with open(lib.HERE + "/step4_report.json", "w") as f:
    f.write(json.dumps(rep, indent=1, default=float))
print(json.dumps({k: rep[k] for k in ("shell_solid", "wall_check", "web_check", "clearance", "time_s")}, indent=1, default=float))
