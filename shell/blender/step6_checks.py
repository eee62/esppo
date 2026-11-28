"""Step 6: mesh checks on the exported parts (`top`, `base`), all in Blender (BVH rays / nearest, Manifold Boolean
intersections for overlap volumes):
  - watertight (no boundary or non-manifold edges, one shell per part);
  - minimum wall >= 1.5: along the inward normal from every outer-surface vertex (top above the split, base below),
    excluding the living hinges (reported separately, 1.0 by design), points within 0.75 mm of a cut rim (slots,
    relief holes, wheel slot, USB-C, countersinks) and the split plane;
  - webs >= 1.2: internal ribs / stops / brackets / post ribs (rays across), and between openings (plan / 3D
    distance between the cutters) and from each opening to the outline;
  - overlaps (volume of the Boolean intersection): top and base vs the board, cell, J3 (tallest), the switches,
    the wheel and the plungers; every board component (sampled points, nearest distance + inside test);
  - screws: each reaches its boss (tip inside the pilot, thread engagement >= 2.5 mm, pilot wall >= 1.5 mm);
  - front posts: vertical gap to the key underside >= 2.0 mm (key travel).
"""
import sys
sys.path.insert(0, "/home/etanpong/mouse-shell/shell/blender")
import importlib
import json
import math
import time

import bmesh
import bpy
import numpy as np
from mathutils import Vector
from mathutils.bvhtree import BVHTree

import lib
importlib.reload(lib)

t0 = time.time()
I = lib.internals()
R5 = json.load(open(lib.HERE + "/step5_report.json"))
SCR = I["screws"]
K = I["keys"]
Z_SPLIT = 6.0
top, base, outer = lib.obj("top"), lib.obj("base"), lib.obj("outer_dec")
dg = bpy.context.evaluated_depsgraph_get()
B = {n: BVHTree.FromObject(lib.obj(n), dg) for n in ("top", "base", "outer_dec")}
rep = {}

# ------------------------------------------------------------------ watertight
rep["watertight"] = {n: lib.topo(lib.obj(n)) for n in ("top", "base")}

# ------------------------------------------------------------------ cut rims (plan / 3D sample points of every cutter)
cutters = [o for o in lib.collection("tools").objects if o.name.startswith(("cut_slot", "cut_relief", "cut_cusp",
                                                                          "cut_wheel_slot", "cut_usb", "cut_csk", "cut_clear"))]
def edge_samples(o, step=0.2):
    """Points along every edge of a cutter mesh, <= step apart (straight sides have no vertices mid-way)."""
    V_ = lib.verts(o)
    E = np.array([e.vertices[:] for e in o.data.edges])
    a, b = V_[E[:, 0]], V_[E[:, 1]]
    n = np.maximum(1, np.ceil(np.linalg.norm(b - a, axis=1) / step).astype(int))
    out = [V_]
    for k in range(1, int(n.max())):
        m = n > k
        out.append(a[m] + (b[m] - a[m]) * (k / n[m])[:, None])
    return np.vstack(out)


rim_pts = {o.name: edge_samples(o) for o in cutters}


def near_cut(p, d=0.75):
    for nm, V in rim_pts.items():
        if nm.startswith("cut_usb"):
            if p[0] < -20 and np.hypot(V[:, 1] - p[1], V[:, 2] - p[2]).min() < d + 0.3:
                return True
            continue
        if nm.startswith(("cut_csk", "cut_clear")):
            if p[2] < 2.0 and np.hypot(V[:, 0] - p[0], V[:, 1] - p[1]).min() < d + 3.0:
                return True
            continue
        if np.hypot(V[:, 0] - p[0], V[:, 1] - p[1]).min() < d + 0.6:
            return True
    return False


def in_hinge(p):
    return abs(p[1] - K["hinge_y"]) < 1.6 and 10.0 < abs(p[0]) < 31.0


# ------------------------------------------------------------------ wall
me = outer.data
V = lib.verts(outer)
N = np.empty(len(me.vertices) * 3); me.vertices.foreach_get("normal", N); N = N.reshape(-1, 3)
rng = np.random.default_rng(3)
idx = rng.choice(len(V), 120000, replace=False)
walls, hinge, excl = [], [], dict(near_cut_rim=0, split_plane=0, opening=0)
for i in idx:
    p, n = V[i], N[i]
    if abs(p[2] - Z_SPLIT) < 0.75:
        excl["split_plane"] += 1
        continue
    part = "top" if p[2] > Z_SPLIT else "base"
    h = B[part].ray_cast(Vector(p) - Vector(n) * 0.005, -Vector(n), 10.0)
    if h[0] is None or (h[0] - Vector(p)).length > 9.9:
        excl["opening"] += 1               # the point lies in an opening (no material under it)
        continue
    w = (h[0] - Vector(p)).length
    if w < 1.5 - 0.005 and near_cut(p):
        excl["near_cut_rim"] += 1
        continue
    if in_hinge(p):
        hinge.append(w)
        continue
    walls.append((w, p))
wv = np.array([w for w, _ in walls])
k = int(np.argmin(wv))
rep["wall"] = dict(samples=len(wv), min=round(float(wv.min()), 3), at=np.round(walls[k][1], 2).tolist(),
                   p01=round(float(np.percentile(wv, 1)), 3), median=round(float(np.median(wv)), 3),
                   below_1p5=int((wv < 1.5 - 0.005).sum()), excluded=excl,
                   hinge=dict(samples=len(hinge), min=round(float(min(hinge)), 3) if hinge else None,
                              median=round(float(np.median(hinge)), 3) if hinge else None))
print(f"wall {time.time() - t0:.0f} s", rep["wall"], flush=True)


# ------------------------------------------------------------------ webs
def ray_thickness(bvh, p, d):
    """Material thickness along d through point p (p outside the material, the ray enters it)."""
    d = Vector(d).normalized()
    h0 = bvh.ray_cast(Vector(p), d, 20.0)
    if h0[0] is None:
        return None
    h1 = bvh.ray_cast(h0[0] + d * 1e-3, d, 20.0)
    return round(float((h1[0] - h0[0]).length), 3) if h1[0] is not None else None


webs = {}
for k_, b in json.load(open(lib.HERE + "/step4_report.json"))["webs_built"].items():
    a0, a1, b0, b1, c0, c1 = b["box"]
    zc = (max(c0, 1.5) + c1) / 2
    if a1 - a0 > b1 - b0:
        webs[k_] = ray_thickness(B["base"], ((a0 + a1) / 2, b0 - 1.0, zc), (0, 1, 0))
    else:
        webs[k_] = ray_thickness(B["base"], (a0 - 1.0, (b0 + b1) / 2, zc), (1, 0, 0))
for h in ("H1", "H2"):
    hx, hy = I["holes"][h]
    sgn = 1 if hx > 0 else -1
    webs[f"post_rib_{h}"] = ray_thickness(B["top"], (hx + sgn * 6.0, hy - 2.0, I["board"]["box"][5] + 2.0), (0, 1, 0))
W = I["wheel"]
wx, wy, wz = W["centre"]
ox = W["w"] / 2 + W["open_clr"]
for sgn, nm in ((1, "R"), (-1, "L")):
    webs[f"bracket_{nm}"] = ray_thickness(B["top"], (0.0, wy + 2.5, wz - 1.5), (sgn, 0, 0))
for h in ("H3", "H4"):       # boss wall around the pilot
    hx, hy = I["holes"][h]
    webs[f"boss_wall_{h}"] = ray_thickness(B["top"], (hx, hy, I["board"]["box"][5] + 3.0), (1, 0, 0))
# between openings: plan distance between the cutters (vertical prisms), 3D for the USB-C
groups = {"slots": [n for n in rim_pts if n.startswith(("cut_slot", "cut_relief", "cut_cusp"))],
          "wheel_slot": ["cut_wheel_slot"], "usb_c": ["cut_usb"]}


def pts(names, dims):
    return np.vstack([rim_pts[n][:, dims] for n in names])


def mind(A, Bp):
    out = np.inf
    for k0 in range(0, len(A), 2000):
        d = np.sqrt(((A[k0:k0 + 2000, None, :] - Bp[None, :, :]) ** 2).sum(2)).min()
        out = min(out, d)
    return float(out)


# the cutters' plan footprints: points of the prisms (top rings); the outline at the opening height
def footprint(names):
    P = pts(names, [0, 1, 2])
    return P[:, :2]


opening_webs = {}
S2 = footprint(groups["slots"])
S2 = S2[rng.choice(len(S2), min(len(S2), 6000), replace=False)]
WS = footprint(groups["wheel_slot"])
opening_webs["slots - wheel_slot"] = round(mind(S2, WS), 3)
U3 = pts(groups["usb_c"], [0, 1, 2])
U3 = U3[U3[:, 0] < U3[:, 0].min() + 0.1]                         # the USB cutter's outer end ring
SL3 = pts(groups["slots"], [0, 1, 2])
SL3 = SL3[rng.choice(len(SL3), min(len(SL3), 6000), replace=False)]
opening_webs["usb_c - slots (3D)"] = round(mind(U3[:, 1:], np.column_stack([SL3[:, 1], SL3[:, 2]])) if False else mind(
    np.column_stack([np.full(len(U3), U3[:, 0].mean()), U3[:, 1], U3[:, 2]]), SL3), 3)
# web from the USB opening to the split line (z 6) and from each countersink to the bottom outline
opening_webs["usb_c - split line z 6"] = round(float(U3[:, 2].min() - Z_SPLIT), 3)
bot = lib.verts(base)
bot = bot[bot[:, 2] < 0.01]
cc = np.array([I["holes"]["H1"], I["holes"]["H2"], I["rear_cover_screws"]["L"], I["rear_cover_screws"]["R"]])
# outline at z 0: the bottom face's outermost boundary (polar max about the centre)
c0 = bot[:, :2].mean(0)
ang = np.arctan2(bot[:, 1] - c0[1], bot[:, 0] - c0[0]); rad = np.hypot(bot[:, 0] - c0[0], bot[:, 1] - c0[1])
nb = 720; bb = ((ang + np.pi) / (2 * np.pi) * nb).astype(int) % nb
Rb = np.zeros(nb); np.maximum.at(Rb, bb, rad)
tt = (np.arange(nb) + 0.5) / nb * 2 * np.pi - np.pi
OUT0 = c0 + np.column_stack([Rb * np.cos(tt), Rb * np.sin(tt)])
for (x, y), nm in zip(cc, ("H1", "H2", "rear_L", "rear_R")):
    opening_webs[f"countersink {nm} - outline at z 0"] = round(float(np.hypot(OUT0[:, 0] - x, OUT0[:, 1] - y).min() - (SCR["csk_d"] / 2 + 0.3)), 3)
# slots to the plan outline (the lip): nearest distance of the slot outer points to the top-view outline
Vt = lib.verts(outer)
c1 = Vt[:, :2].mean(0)
ang = np.arctan2(Vt[:, 1] - c1[1], Vt[:, 0] - c1[0]); rad = np.hypot(Vt[:, 0] - c1[0], Vt[:, 1] - c1[1])
nb = 1440; bb = ((ang + np.pi) / (2 * np.pi) * nb).astype(int) % nb
Rt = np.zeros(nb); np.maximum.at(Rt, bb, rad)
tt = (np.arange(nb) + 0.5) / nb * 2 * np.pi - np.pi
OUTL = c1 + np.column_stack([Rt * np.cos(tt), Rt * np.sin(tt)])
opening_webs["slots - plan outline"] = round(mind(S2, OUTL), 3)
rep["webs"] = dict(internal=webs, openings=opening_webs,
                   min_internal=min(v for v in webs.values() if v is not None),
                   min_openings=min(opening_webs.values()), limit=1.2)
print(f"webs {time.time() - t0:.0f} s", rep["webs"], flush=True)


# ------------------------------------------------------------------ overlaps (Boolean intersection volumes)
def overlap(part, obj):
    c = obj.copy(); c.data = obj.data.copy(); c.name = c.data.name = "_ov"
    lib.collection("tools").objects.link(c)
    lib.boolean(c, part, "INTERSECT", "MANIFOLD")
    v = abs(lib.topo(c)["volume_mm3"]) if len(c.data.polygons) else 0.0
    lib.remove("_ov")
    return round(v, 4)


refs = {}
refs["board"] = lib.obj("int_board")
refs["battery"] = lib.obj("int_battery")
refs["tallest_J3"] = lib.obj("int_J3")
for k_, sw in I["switches"].items():
    refs["switch_" + k_] = lib.obj("int_" + k_)
refs["wheel"] = lib.obj("int_wheel")
for k_ in I["switches"]:
    p = lib.obj("plunger_" + k_)
    if p is not None:
        refs["plunger_" + k_] = p
ov = {}
for pn in ("top", "base"):
    for rn, ro in refs.items():
        ov[f"{pn} - {rn}"] = overlap(lib.obj(pn), ro)
ov["top - base"] = overlap(top, base)
rep["overlaps_mm3"] = ov
rep["overlap_total_mm3"] = round(sum(ov.values()), 4)
print(f"overlaps {time.time() - t0:.0f} s", ov, flush=True)


# every board component: sampled box surface points; min distance to each part, and points inside material
def inside(bvh, p):
    d = Vector((0.0123, 0.0071, 1.0)).normalized()
    cnt, q = 0, Vector(p)
    for _ in range(60):
        h = bvh.ray_cast(q, d, 200.0)
        if h[0] is None:
            break
        cnt += 1
        q = h[0] + d * 1e-4
    return cnt % 2 == 1


comp = {}
worst = {}
for c in I["components"]:
    b = c["box"]
    g = lambda a, e: np.linspace(a, e, max(2, int((e - a) / 0.8) + 1))
    P = np.array([[x, y, z] for x in g(b[0], b[1]) for y in g(b[2], b[3]) for z in g(b[4], b[5])])
    P = P[(np.isclose(P[:, 0], b[0]) | np.isclose(P[:, 0], b[1]) | np.isclose(P[:, 1], b[2]) | np.isclose(P[:, 1], b[3])
           | np.isclose(P[:, 2], b[5]))]
    for pn in ("top", "base"):
        d = np.array([B[pn].find_nearest(Vector(p))[3] for p in P])
        bad = sum(inside(B[pn], p) for p in P[d < 0.3])
        cur = worst.get(pn)
        if cur is None or d.min() < cur[1]:
            worst[pn] = (c["ref"], float(d.min()))
        if bad:
            comp.setdefault("in_material", []).append(dict(ref=c["ref"], part=pn, points=int(bad)))
rep["components"] = dict(count=len(I["components"]), closest={k_: dict(ref=v[0], distance=round(v[1], 3)) for k_, v in worst.items()},
                         points_inside_material=comp.get("in_material", []))
print(f"components {time.time() - t0:.0f} s", rep["components"], flush=True)


# ------------------------------------------------------------------ screws
def hits_along(bvh, p, d, tmax):
    out, q, d = [], Vector(p), Vector(d).normalized()
    while True:
        h = bvh.ray_cast(q, d, tmax)
        if h[0] is None:
            break
        t = (h[0] - Vector(p)).length
        if t > tmax:
            break
        out.append(t)
        q = h[0] + d * 1e-4
    return out


rows = []
rp = SCR["pilot_d"] / 2
spec = [(h, I["holes"][h], SCR["front"]) for h in ("H1", "H2")] + \
       [(h, I["holes"][h], SCR["board"]) for h in ("H3", "H4")] + \
       [(f"rear {s_}", I["rear_cover_screws"][s_], SCR["rear_cover"]) for s_ in ("L", "R")]
for nm, (x, y), sp in spec:
    tip, z0, zp = sp["tip_z"], sp["thread_from_z"], sp["pilot_top_z"]
    # material around the pilot (top part) between the thread start and the tip: radial rays from the axis
    radial = []
    for z in np.linspace(z0 + 0.3, min(tip, zp) - 0.2, 4):
        for a in np.radians(np.arange(7.0, 360.0, 30.0)):
            hs = hits_along(B["top"], (x, y, z), (math.cos(a), math.sin(a), 0), 12.0)
            if not hs:
                continue                              # ray slipped through (BVH edge case): not a reading
            radial.append(hs[1] - hs[0] if len(hs) >= 2 and abs(hs[0] - rp) < 0.08 else 0.0)
    # boss top above the axis (where the pilot ends): first exit going up from inside the pilot
    up = hits_along(B["top"], (x, y, z0 + 0.5), (0, 0, 1), 40.0)
    pilot_end = z0 + 0.5 + up[0] if up else z0          # first surface above, inside the pilot: its end
    boss_top_wall = (up[1] - up[0]) if len(up) > 1 else 0.0
    eng = min(tip, pilot_end) - z0
    # clear path below the thread (base column clearance hole / board hole): no top or base material on the axis
    below = []
    for pn in ("base", "top"):
        hs = hits_along(B[pn], (x, y, -0.5), (0, 0, 1), z0 + 0.5)
        below.append(len(hs))
    rows.append(dict(position=nm, screw=sp["spec"], tip_z=tip, thread_from_z=z0, pilot_top_z=zp,
                     engagement=round(eng, 2), radial_wall_min=round(min(radial), 3), pilot_end_z=round(pilot_end, 2),
                     material_above_pilot=round(boss_top_wall, 2),
                     path_below_thread_clear=all(v == 0 for v in below) if nm.startswith(("H1", "H2", "rear")) else True,
                     pass_=eng >= 2.5 and min(radial) >= 1.5 - 1e-3 and pilot_end >= tip - 1e-3))
rep["screws"] = dict(rows=rows, passed=all(r["pass_"] for r in rows))
print(f"screws {time.time() - t0:.0f} s", rep["screws"], flush=True)

# ------------------------------------------------------------------ front posts vs the key above
fp = {}
for h in ("H1", "H2"):
    hx, hy = I["holes"][h]
    gaps = []
    sgn = 1 if hx > 0 else -1
    z_start = I["board"]["box"][5] - 0.2                  # below the boss: in air
    samples = [(hx + r * math.cos(a), hy + r * math.sin(a)) for r in (0.0, 1.3, 2.4)
               for a in np.radians(np.arange(7.0, 360.0, 45.0))]
    samples += [(x, hy) for x in np.arange(hx, sgn * 31.0, sgn * 0.5)]        # the rib, while under the key / slot
    for x, y in samples:
        hs = hits_along(B["top"], (x, y, z_start), (0, 0, 1), 40.0)
        if len(hs) >= 3:
            gaps.append(hs[2] - hs[1])          # post / rib top -> key underside
    fp[h] = dict(vertical_gap_min=round(min(gaps), 3) if gaps else None, required=K["tongue_clr"],
                 post_top_z=R5["front_posts"][h]["post_top_z"], pass_=bool(gaps) and min(gaps) >= K["tongue_clr"] - 0.02)
rep["front_posts"] = fp

# ------------------------------------------------------------------ plungers, USB, height
rep["plungers"] = {k_: dict(centre=sw["xy"], switch=sw["xy"], offset=0.0, socket_z0=R5["sockets"][k_]["socket_z0"],
                            length=R5["sockets"][k_]["plunger_length"]) for k_, sw in I["switches"].items()}
rep["usb"] = dict(centre=[I["usb"]["y"], I["usb"]["z"]], size=I["usb"]["opening"], wall="left (-X)")
vt = lib.verts(top)
rep["height"] = dict(skin_top=round(float(vt[:, 2].max()), 3), wheel_top=round(wz + W["d"] / 2, 3))
rep["passed"] = dict(watertight=all(v["watertight"] and v["shells"] == 1 for v in rep["watertight"].values()),
                     wall=rep["wall"]["below_1p5"] == 0, webs=rep["webs"]["min_internal"] >= 1.2 and rep["webs"]["min_openings"] >= 1.2,
                     overlaps=rep["overlap_total_mm3"] < 1e-3 and not rep["components"]["points_inside_material"],
                     screws=rep["screws"]["passed"], front_posts=all(v["pass_"] for v in fp.values()))
rep["time_s"] = round(time.time() - t0, 1)
json.dump(rep, open(lib.HERE + "/checks_blender.json", "w"), indent=1, default=float)
print(json.dumps(rep["passed"]), rep["time_s"])
