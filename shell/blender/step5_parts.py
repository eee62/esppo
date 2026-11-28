"""Step 5: split the walled shell (shell_solid, step 4) at Z_SPLIT into `base` and `top`, and add / cut the features.

Positions and sizes from internals.json (shell_model.py, option B). Every feature is a closed mesh joined with a
Boolean modifier (Manifold solver).

base (z 0 ... Z_SPLIT): floor + skirt + cell ribs / stops (step 4); 4 cover-screw columns (H1 / H2 to the board
  bottom, rear L / R to REAR_IFACE_Z), each with a 2.8 clearance hole and a 90 deg countersink for an M2.5 flat head.
top (z >= Z_SPLIT): the dome;
  keys: two keys (0.6 mm slots, R2 free corners, side slots run back past the hinge into 1.6 relief holes), living
    hinges at y = 10 (groove r 1.25 leaving 1.0 mm skin), a fixed spine around the wheel bowl between them;
  plunger sockets under each key, centred on SW_L1 / SW_R1 (boss 6.0, hole 2.6 x 2.5);
  board bosses at H1 - H4 (5.2, 2.1 pilots): H1 / H2 lie under the keys, so they stop KEY_CLR below the key
    underside and are tied to the fixed side wall by a rib;
  rear cover bosses (6.0) at (+-17, -51) from REAR_IFACE_Z, 2.1 pilots;
  wheel: slot through the bowl floor (tyre + 0.6 at the sides and ends), two brackets with 2.15 axle seats and a
    1.7 snap-in throat;
  USB-C: 13.15 x 7.3 stadium opening in the left wall, centred on J5.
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
K = I["keys"]
SCR = I["screws"]
Z_SPLIT = 6.0
WALL = 1.5
EMB = 0.6                 # features sunk this far into the skin
KEY_CLR = K["tongue_clr"]     # 2.0: fixed features stay this far below the key underside
SLOT = K["slot"]              # 0.6
HINGE_Y = K["hinge_y"]        # 10
HINGE_T = K["hinge_t"]        # 1.0
GROOVE_R = 1.25
RELIEF_D = 1.6
SLOT_REAR_Y = HINGE_Y - GROOVE_R - RELIEF_D / 2 - 0.3     # 7.65
KEY_X_OUT = 30.0              # outer edge of each key (|x|); the outer slot runs to 30.6
LIP = K["lip"]                # 4.0: fixed skin between the front slot and the plan outline
CORNER_R = 2.0
KEEPOUT_MARGIN = 0.3          # beyond the slot only fixed skin, which does not move: a small margin is enough
WEB = 1.5
SOLVER = "MANIFOLD"
rep = {}

shell = lib.obj("shell_solid")
outer = lib.obj("outer_dec")
dg = bpy.context.evaluated_depsgraph_get()
bvh_shell = BVHTree.FromObject(shell, dg)
DOWN = Vector((0, 0, -1))


def z_hits(x, y):
    """Downward ray from z 80 through the shell: list of hit heights (outer top first, then the inner skin, ...)."""
    out, q = [], Vector((float(x), float(y), 80.0))
    for _ in range(8):
        h = bvh_shell.ray_cast(q, DOWN, 100.0)
        if h[0] is None:
            break
        out.append(h[0].z)
        q = h[0] + DOWN * 1e-4
    return out


def z_outer(x, y):
    h = z_hits(x, y)
    return h[0] if h else np.nan


def z_inner(x, y):
    """Underside of the top skin (second hit)."""
    h = z_hits(x, y)
    return h[1] if len(h) > 1 else np.nan


def zmap(fn, xs, ys):
    return np.array([[fn(x, y) for y in ys] for x in xs])


def dup(o, name, coll="work"):
    lib.remove(name)
    c = o.copy(); c.data = o.data.copy(); c.name = c.data.name = name
    lib.collection(coll).objects.link(c)
    return c


def union(target, tools):
    for t in tools:
        lib.boolean(target, t, "UNION", SOLVER)
    return target


def diff(target, tools):
    for t in tools:
        lib.boolean(target, t, "DIFFERENCE", SOLVER)
    return target


def miter_normals(P, side):
    """Per-vertex offset directions of a plan polyline (to the left for side +1), mitred: an offset by w along them
    keeps every segment exactly w away (square corners get the full width)."""
    seg = np.diff(P, axis=0)
    seg /= np.linalg.norm(seg, axis=1)[:, None]
    ns = side * np.column_stack([-seg[:, 1], seg[:, 0]])          # segment normals
    out = np.empty_like(P)
    out[0], out[-1] = ns[0], ns[-1]
    m = ns[:-1] + ns[1:]
    m /= np.linalg.norm(m, axis=1)[:, None]
    out[1:-1] = m / np.maximum((m * ns[:-1]).sum(1), 0.3)[:, None]
    return out


def ribbon_prism(name, pts, width, zbot, ztop, side=1.0):
    """Vertical slot cutter along a plan polyline pts (N x 2): the band between pts and pts offset by `width` to the
    `side` (+1 = left of the walking direction), from zbot[i] to ztop[i] at each point."""
    P = np.asarray(pts, float)
    Q = P + width * miter_normals(P, side)
    n = len(P)
    V = []
    for i in range(n):
        V += [[*P[i], zbot[i]], [*Q[i], zbot[i]], [*Q[i], ztop[i]], [*P[i], ztop[i]]]
    F = []
    for i in range(n - 1):
        a, b = 4 * i, 4 * (i + 1)
        for k in range(4):
            F.append([a + k, b + k, b + (k + 1) % 4, a + (k + 1) % 4])
    F.append([3, 2, 1, 0])
    e = 4 * (n - 1)
    F.append([e, e + 1, e + 2, e + 3])
    o = lib.mesh_poly(name, V, F, "tools")
    bm = bmesh.new(); bm.from_mesh(o.data); bmesh.ops.recalc_face_normals(bm, faces=bm.faces); bm.to_mesh(o.data); bm.free()
    return o


def stadium(name, cx, cy, cz, w, h, x0, x1, n=24):
    """Stadium (w along y, h along z, round ends) in the y-z plane, extruded along x from x0 to x1."""
    r = h / 2
    a1 = np.linspace(-np.pi / 2, np.pi / 2, n)
    right = np.column_stack([cy + (w / 2 - r) + r * np.cos(a1), cz + r * np.sin(a1)])
    left = np.column_stack([cy - (w / 2 - r) - r * np.cos(a1), cz - r * np.sin(a1)])
    poly = np.vstack([right, left])
    m = len(poly)
    V = [[x0, y, z] for y, z in poly] + [[x1, y, z] for y, z in poly]
    F = [[i, (i + 1) % m, m + (i + 1) % m, m + i] for i in range(m)] + [list(range(m))[::-1], list(range(m, 2 * m))]
    o = lib.mesh_poly(name, V, F, "tools")
    bm = bmesh.new(); bm.from_mesh(o.data); bmesh.ops.recalc_face_normals(bm, faces=bm.faces); bm.to_mesh(o.data); bm.free()
    return o


def rounded_rect_prism(name, x0, x1, y0, y1, r, z0, z1, n=10):
    pts = []
    for cx, cy, a0 in ((x1 - r, y1 - r, 0), (x0 + r, y1 - r, 90), (x0 + r, y0 + r, 180), (x1 - r, y0 + r, 270)):
        for a in np.radians(np.linspace(a0, a0 + 90, n)):
            pts.append((cx + r * math.cos(a), cy + r * math.sin(a)))
    return lib.prism_solid(name, np.array(pts), z0, z1)


def capped_tube(name, path, r, n=24):
    """Tube of radius r along a 3D polyline, rings perpendicular to the path, flat end caps."""
    P = np.asarray(path, float)
    t = np.gradient(P, axis=0)
    t /= np.linalg.norm(t, axis=1)[:, None]
    V = []
    for p, tt in zip(P, t):
        e1 = np.array([0.0, 1.0, 0.0]) - tt[1] * tt
        e1 /= np.linalg.norm(e1)
        e2 = np.cross(tt, e1)
        for a in np.linspace(0, 2 * np.pi, n, endpoint=False):
            V.append(p + r * (math.cos(a) * e1 + math.sin(a) * e2))
    m = len(P)
    F = [[i * n + k, i * n + (k + 1) % n, (i + 1) * n + (k + 1) % n, (i + 1) * n + k] for i in range(m - 1) for k in range(n)]
    F += [list(range(n))[::-1], list(range((m - 1) * n, m * n))]
    o = lib.mesh_poly(name, V, F, "tools")
    bm = bmesh.new(); bm.from_mesh(o.data); bmesh.ops.recalc_face_normals(bm, faces=bm.faces); bm.to_mesh(o.data); bm.free()
    return o


def round_corner(P, i, r):
    """Replace vertex i of a polyline by a quadratic Bezier from r before to r after it (approx. arc of radius ~r)."""
    a, c, b = P[i - 1], P[i], P[i + 1]
    u = (a - c) / np.linalg.norm(a - c)
    v = (b - c) / np.linalg.norm(b - c)
    ang = math.acos(max(-1.0, min(1.0, float(u @ v))))
    d = r / math.tan(ang / 2)                     # tangent length of an arc of radius r
    p0, p2 = c + u * d, c + v * d
    s = np.linspace(0, 1, 13)[:, None]
    arc = (1 - s) ** 2 * p0 + 2 * s * (1 - s) * c + s ** 2 * p2
    return np.vstack([P[:i], arc, P[i + 1:]])


def resample(P, step):
    """Subdivide every segment to <= step, keeping every original vertex (square corners stay exact)."""
    out = [P[0]]
    for a_, b_ in zip(P[:-1], P[1:]):
        L = np.linalg.norm(b_ - a_)
        if L < 1e-9:
            continue
        n = max(1, int(np.ceil(L / step)))
        out += [a_ + (b_ - a_) * k / n for k in range(1, n + 1)]
    return np.array(out)


# =============================================================================================== plan geometry
# top-view outline (polar envelope of the outer surface) and the front lip line (LIP inside it)
V = lib.verts(outer)
c0 = np.array([(V[:, 0].min() + V[:, 0].max()) / 2, (V[:, 1].min() + V[:, 1].max()) / 2])
ang = np.arctan2(V[:, 1] - c0[1], V[:, 0] - c0[0])
rad = np.hypot(V[:, 0] - c0[0], V[:, 1] - c0[1])
nb = 1440
b = ((ang + np.pi) / (2 * np.pi) * nb).astype(int) % nb
R = np.zeros(nb); np.maximum.at(R, b, rad)
tt = (np.arange(nb) + 0.5) / nb * 2 * np.pi - np.pi
OUTLINE = c0 + np.column_stack([R * np.cos(tt), R * np.sin(tt)])


def dist_to_outline(Q):
    A, B = OUTLINE, np.roll(OUTLINE, -1, axis=0)
    AB = B - A
    L2 = (AB ** 2).sum(1)
    out = np.empty(len(Q))
    for k in range(0, len(Q), 400):
        q = Q[k:k + 400, None, :]
        t_ = np.clip(((q - A) * AB).sum(2) / L2, 0, 1)
        out[k:k + 400] = np.sqrt((((A + t_[..., None] * AB) - q) ** 2).sum(2)).min(1)
    return out


def y_front(x, lip=LIP):
    """Largest y (front half) at which (x, y) lies `lip` inside the plan outline."""
    ys = np.arange(30.0, 80.0, 0.02)
    Q = np.column_stack([np.full(len(ys), x), ys])
    d = dist_to_outline(Q)
    ymax_in = OUTLINE[np.abs(OUTLINE[:, 0] - x) < 1.0][:, 1].max()
    ok = (d >= lip) & (ys < ymax_in)
    return float(ys[ok].max())


# bowl rim -> spine half-width: the bowl is where the outer top lies below a biharmonic fill of the top heights
# around it (the dome without the bowl); the spine runs SPINE_CLR beyond the rim
wx, wy, wz = I["wheel"]["centre"]
gx = np.arange(-20, 20.01, 0.4)
gy = np.arange(wy - 32, wy + 30.01, 0.4)
ZT = zmap(z_outer, gx, gy)
GX, GY = np.meshgrid(gx, gy, indexing="ij")
bowl_rep = json.load(open(lib.HERE + "/step2_report.json"))["bowl"]
zf = bowl_rep["floor_z"]
DX, DY = GX - wx, GY - wy
DYW = np.minimum(DY, 0)
rho = np.maximum(np.hypot(DX / bowl_rep["A"], DYW / bowl_rep["B"]), 1e-9)
kk = np.maximum(1 - 1 / rho, 0)
fb = zf + bowl_rep["KX"] * (kk * DX) ** 2 + bowl_rep["KY"] * (kk * DYW) ** 2


def dilate(M, n):
    M = M.copy()
    for _ in range(n):
        M = M | np.roll(M, 1, 0) | np.roll(M, -1, 0) | np.roll(M, 1, 1) | np.roll(M, -1, 1)
    return M


region = dilate(fb < ZT + 0.5, 10)                     # + 4 mm: the rim round
region[[0, 1, -2, -1], :] = False
region[:, [0, 1, -2, -1]] = False
dome, _ = lib.biharmonic_fill(ZT, region, iters=30000, tol=1e-8)
rim = (dome - ZT) > 0.05
rim_x = np.abs(GX[rim] - wx)
rim_y = GY[rim]
SPINE_CLR = 0.8
SPINE_HW = float(rim_x[rim_y >= SLOT_REAR_Y - 1].max()) + SPINE_CLR   # inner face of the inner slot
X_IN = SPINE_HW + SLOT                                                  # key inner edge
Y_SF = float(rim_y.max()) + 1.5                                         # spine front (key edge in front of the bowl)
SOCKET_D = K["socket_d"]
for k_, sw in I["switches"].items():
    room = abs(sw["xy"][0]) - X_IN - 0.3
    if room < SOCKET_D / 2:
        SOCKET_D = max(5.2, 2 * room)
rep["spine"] = dict(rim_half_width=round(SPINE_HW - SPINE_CLR, 2), spine_half_width=round(SPINE_HW, 2),
                    key_inner_edge=round(X_IN, 2), spine_front_y=round(Y_SF, 2), socket_d=round(SOCKET_D, 2))
print("spine", rep["spine"], f"{time.time() - t0:.0f} s", flush=True)


# =============================================================================================== keys: slots
def key_path(sign):
    """Plan boundary of one key (sign +1 right, -1 left), walked so that the slot lies on its left
    (right key) / right (left key): rear inner end -> spine front -> centre -> front lip -> outer edge -> rear."""
    xo = KEY_X_OUT
    xs_f = np.arange(SLOT / 2, xo + 1e-9, 0.5)
    front = np.array([[sign * x, y_front(sign * x)] for x in xs_f])
    P = np.vstack([[sign * X_IN, SLOT_REAR_Y], [sign * X_IN, Y_SF], [sign * SLOT / 2, Y_SF], front,
                   [sign * xo, SLOT_REAR_Y]])
    # round the outer front corner (convex) and the spine corner (concave); the two corners at the centre slot stay
    # square, so the two keys' slot bands meet there in a straight T (a rounded pair would leave a pointed tooth of
    # fixed material between them)
    for idx in (len(front) + 2, 1):
        P = round_corner(P, idx, CORNER_R)
    return resample(P, 0.3)


def key_polygon(path):
    return np.vstack([path, [path[0]]])


def in_poly(poly, Q):
    x, y = Q[:, 0], Q[:, 1]
    A, B = poly[:-1], poly[1:]
    ins = np.zeros(len(Q), bool)
    for (ax, ay), (bx_, by_) in zip(A, B):
        c = ((ay > y) != (by_ > y)) & (x < ax + (y - ay) * (bx_ - ax) / ((by_ - ay) if by_ != ay else 1e-12))
        ins ^= c
    return ins


KEYS = {}
slot_objs, relief_objs = [], []
for sign, nm in ((1, "R"), (-1, "L")):
    path = key_path(sign)
    side = 1.0 if sign > 0 else -1.0
    Q = path + SLOT * miter_normals(path, side)
    zi = np.array([min(z_inner(*p), z_inner(*q)) for p, q in zip(path, Q)])
    zo = np.array([max(z_outer(*p), z_outer(*q)) for p, q in zip(path, Q)])
    assert np.isfinite(zi).all() and np.isfinite(zo).all(), "slot path off the top skin"
    slot_objs.append(ribbon_prism(f"cut_slot_{nm}", path, SLOT, zi - 0.4, zo + 1.0, side))
    for end in (0, -1):
        cx, cy = (path[end] + Q[end]) / 2
        o = lib.cyl_obj(f"cut_relief_{nm}{end}", cx, cy, z_inner(cx, cy) - 0.4, z_outer(cx, cy) + 1.0, RELIEF_D, 32, "tools")
        relief_objs.append(o)
    KEYS[nm] = dict(path=path, poly=key_polygon(path))
rep["keys"] = {nm: dict(x_range=[round(float(v["path"][:, 0].min()), 2), round(float(v["path"][:, 0].max()), 2)],
                        y_range=[round(float(v["path"][:, 1].min()), 2), round(float(v["path"][:, 1].max()), 2)])
               for nm, v in KEYS.items()}
for k_, sw in I["switches"].items():
    nm = "L" if sw["xy"][0] < 0 else "R"
    c = np.array([sw["xy"]])
    rep["keys"][nm]["switch_" + k_ + "_under_key"] = bool(in_poly(KEYS[nm]["poly"], c)[0])

# =============================================================================================== hinges
bvh_outer = BVHTree.FromObject(outer, dg)
groove_objs = []
for sign, nm in ((1, "R"), (-1, "L")):
    xs = np.linspace(X_IN - SLOT / 2, KEY_X_OUT + SLOT / 2, 60) * sign
    axis = []
    for x in xs:
        p = Vector((float(x), HINGE_Y, z_outer(x, HINGE_Y)))
        co, n, _, _ = bvh_outer.find_nearest(p)
        axis.append(np.array(co - n * (HINGE_T + GROOVE_R)))
    groove_objs.append(capped_tube(f"cut_hinge_{nm}", np.array(axis), GROOVE_R))

# =============================================================================================== emb body
# outer surface moved inward by WALL - EMB: hanging features are intersected with it, so they sink EMB into the skin
# and never reach the outer surface
emb = dup(outer, "emb_body", "tools")
bm = bmesh.new(); bm.from_mesh(emb.data)          # only above z 3: the 0.5 mm bottom-edge round would fold
bmesh.ops.bisect_plane(bm, geom=bm.verts[:] + bm.edges[:] + bm.faces[:], dist=1e-6, plane_co=(0, 0, 3.0),
                       plane_no=(0, 0, 1), clear_inner=True)
bmesh.ops.holes_fill(bm, edges=[e for e in bm.edges if e.is_boundary], sides=0)
bmesh.ops.triangulate(bm, faces=[f for f in bm.faces if len(f.verts) > 3])
bmesh.ops.recalc_face_normals(bm, faces=bm.faces)
bm.to_mesh(emb.data); bm.free()
dm = emb.modifiers.new("in", "DISPLACE")
dm.direction = "NORMAL"; dm.mid_level = 0.0; dm.strength = -(WALL - EMB)
lib.apply_mods(emb)
print(f"tools ready {time.time() - t0:.0f} s", flush=True)


def hang(name, tool):
    """feature blank intersected with the emb body"""
    lib.boolean(tool, emb, "INTERSECT", SOLVER)
    return tool


# =============================================================================================== split
top = dup(shell, "top")
base = dup(shell, "base")
lib.boolean(top, lib.box_obj("split_top", [-80, 80, -100, 100, Z_SPLIT, 80], "tools"), "INTERSECT", SOLVER)
lib.boolean(base, lib.box_obj("split_base", [-80, 80, -100, 100, -5, Z_SPLIT], "tools"), "INTERSECT", SOLVER)
print(f"split {time.time() - t0:.0f} s", flush=True)

bz_top = I["board"]["box"][5]
bz_bot = I["board"]["box"][4]
H = I["holes"]


def keepout(name, cx, cy, sign):
    """Region under a key (key polygon + slot + KEEPOUT_MARGIN) from KEY_CLR below the key underside up: fixed features are cut
    back to it. Local height-field solid around (cx, cy)."""
    poly = KEYS["R" if sign > 0 else "L"]["poly"]
    xs = np.arange(cx - 10, cx + 10, 0.4)
    ys = np.arange(cy - 6, cy + 6, 0.4)
    X, Y = np.meshgrid(xs, ys, indexing="ij")
    Qp = np.column_stack([X.ravel(), Y.ravel()])
    A, B = poly[:-1], poly[1:]
    AB = B - A
    L2 = (AB ** 2).sum(1)
    q = Qp[:, None, :]
    tt_ = np.clip(((q - A) * AB).sum(2) / L2, 0, 1)
    dd = np.sqrt((((A + tt_[..., None] * AB) - q) ** 2).sum(2)).min(1)
    region_ = (in_poly(poly, Qp) | (dd < SLOT + KEEPOUT_MARGIN)).reshape(X.shape)
    zi = zmap(z_inner, xs, ys)
    bot = np.where(region_ & np.isfinite(zi), np.nan_to_num(zi) - KEY_CLR, 69.0)
    return lib.heightfield_solid(name, xs, ys, np.full_like(bot, 70.0), bot)


# =============================================================================================== top features
feats, cuts = [], []
post_rep = {}
for h in ("H1", "H2"):
    hx, hy = H[h]
    sign = 1 if hx > 0 else -1
    boss = lib.cyl_obj(f"f_post_{h}", hx, hy, bz_top, 70.0, SCR["boss_d"], 48, "tools")
    xa, xb = sorted((hx, sign * 70.0))
    rib = lib.box_obj(f"f_rib_{h}", [xa, xb, hy - WEB / 2, hy + WEB / 2, bz_top + 1.0, 70.0], "tools")
    lib.boolean(boss, rib, "UNION", SOLVER)
    lib.remove(rib.name)
    hang(boss.name, boss)
    ko = keepout(f"ko_{h}", hx + sign * 4, hy, sign)
    lib.boolean(boss, ko, "DIFFERENCE", SOLVER)
    pv = lib.verts(boss)
    post_rep[h] = dict(post_top_z=round(float(pv[np.hypot(pv[:, 0] - hx, pv[:, 1] - hy) < SCR["boss_d"] / 2 + 0.01][:, 2].max()), 3))
    feats.append(boss)
for h in ("H3", "H4"):
    hx, hy = H[h]
    feats.append(hang("", lib.cyl_obj(f"f_boss_{h}", hx, hy, bz_top, 70.0, SCR["boss_d"], 48, "tools")))
for s_, (sx, sy) in I["rear_cover_screws"].items():
    feats.append(hang("", lib.cyl_obj(f"f_rboss_{s_}", sx, sy, I["rear_iface_z"], 70.0, SCR["boss_d_rear"], 48, "tools")))
SOCKET_Z0 = {}
for k_, sw in I["switches"].items():
    sx, sy = sw["xy"]
    a = np.linspace(0, 2 * np.pi, 24, endpoint=False)
    zz = [z_inner(sx + SOCKET_D / 2 * math.cos(t), sy + SOCKET_D / 2 * math.sin(t)) for t in a] + [z_inner(sx, sy)]
    SOCKET_Z0[k_] = float(np.nanmin(zz)) - K["socket_h"]
    feats.append(hang("", lib.cyl_obj(f"f_socket_{k_}", sx, sy, SOCKET_Z0[k_], 70.0, SOCKET_D, 48, "tools")))
    cuts.append(lib.cyl_obj(f"cut_sockethole_{k_}", sx, sy, SOCKET_Z0[k_] - 1.0, SOCKET_Z0[k_] + K["hole_depth"], K["hole_d"], 32, "tools"))
W = I["wheel"]
ox = W["w"] / 2 + W["open_clr"]                                     # 4.6
for sgn in (1, -1):
    xa, xb = sorted((sgn * ox, sgn * (ox + W["bracket_t"])))
    feats.append(hang("", lib.box_obj(f"f_bracket_{'R' if sgn > 0 else 'L'}", [xa, xb, wy - W["bracket_len"] / 2,
                                      wy + W["bracket_len"] / 2, wz - 2.5, 70.0], "tools")))
# wheel slot: where the tyre top rises through the inner skin (at the centre and both opening sides) + open_end
ysw = np.linspace(wy - W["d"] / 2, wy + W["d"] / 2, 401)
ztyre = wz + np.sqrt(np.maximum((W["d"] / 2) ** 2 - (ysw - wy) ** 2, 0))
hit = np.zeros(len(ysw), bool)
for xx in (-ox, 0.0, ox):
    hit |= ztyre >= np.array([z_inner(xx, y) for y in ysw])
wy0, wy1 = float(ysw[hit].min()) - W["open_end"], float(ysw[hit].max()) + W["open_end"]
cuts.append(rounded_rect_prism("cut_wheel_slot", -ox, ox, wy0, wy1, 2.0, wz + 2.0, 70.0))
# axle seats + snap-in throats
cuts.append(lib.cyl_obj("cut_axle", wy, wz, -ox - W["bracket_t"] - 1.0, ox + W["bracket_t"] + 1.0, W["seat_d"], 32, "tools", axis="X"))
cuts.append(lib.box_obj("cut_throat", [-ox - W["bracket_t"] - 1.0, ox + W["bracket_t"] + 1.0, wy - 0.85, wy + 0.85, wz - 4.0, wz], "tools"))
# pilots
for h in ("H1", "H2"):
    cuts.append(lib.cyl_obj(f"cut_pilot_{h}", *H[h], bz_top - 1.0, SCR["front"]["pilot_top_z"], SCR["pilot_d"], 32, "tools"))
for h in ("H3", "H4"):
    cuts.append(lib.cyl_obj(f"cut_pilot_{h}", *H[h], bz_top - 1.0, SCR["board"]["pilot_top_z"], SCR["pilot_d"], 32, "tools"))
for s_, (sx, sy) in I["rear_cover_screws"].items():
    cuts.append(lib.cyl_obj(f"cut_rpilot_{s_}", sx, sy, I["rear_iface_z"] - 1.0, SCR["rear_cover"]["pilot_top_z"], SCR["pilot_d"], 32, "tools"))
# USB-C
U = I["usb"]
cuts.append(stadium("cut_usb", 0, U["y"], U["z"], U["opening"][0], U["opening"][1], -70.0, U["mouth_x"] - 0.5))
print(f"feature tools {time.time() - t0:.0f} s", flush=True)

union(top, feats)
print(f"top features {time.time() - t0:.0f} s", flush=True)
diff(top, slot_objs + relief_objs + groove_objs + cuts)
print(f"top cuts {time.time() - t0:.0f} s", flush=True)

# =============================================================================================== base features
bfeats, bcuts = [], []
cols = [(h, *H[h], bz_bot) for h in ("H1", "H2")] + [(f"rear_{s_}", *xy, I["rear_iface_z"]) for s_, xy in I["rear_cover_screws"].items()]
for nm, x, y, ztop in cols:
    bfeats.append(lib.cyl_obj(f"f_col_{nm}", x, y, 1.0, ztop, SCR["standoff_d"], 48, "tools"))
    bcuts.append(lib.cyl_obj(f"cut_clear_{nm}", x, y, -1.0, ztop + 1.0, SCR["clear_d"], 32, "tools"))
    # 90 deg countersink, csk_d at the bottom face
    r0, r1 = SCR["csk_d"] / 2 + 0.3, SCR["clear_d"] / 2
    a = np.linspace(0, 2 * np.pi, 48, endpoint=False)
    z0c, z1c = -0.3, SCR["csk_d"] / 2 - r1
    Vc = [[x + r0 * math.cos(t), y + r0 * math.sin(t), z0c] for t in a] + [[x + r1 * math.cos(t), y + r1 * math.sin(t), z1c] for t in a]
    Fc = [[i, (i + 1) % 48, 48 + (i + 1) % 48, 48 + i] for i in range(48)] + [list(range(48))[::-1], list(range(48, 96))]
    o = lib.mesh_poly(f"cut_csk_{nm}", Vc, Fc, "tools")
    bm = bmesh.new(); bm.from_mesh(o.data); bmesh.ops.recalc_face_normals(bm, faces=bm.faces); bm.to_mesh(o.data); bm.free()
    bcuts.append(o)
union(base, bfeats)
diff(base, bcuts)
print(f"base {time.time() - t0:.0f} s", flush=True)

# plungers (reference parts for the checks; not exported): tip 0.2 above the actuator, 45 deg taper, body to the
# socket, peg into the socket hole
PL = K["plunger"]
for k_, sw in I["switches"].items():
    sx, sy = sw["xy"]
    zt, zb = PL["tip_z"], SOCKET_Z0[k_]
    rt, rb, rp = PL["tip_d"] / 2, PL["d"] / 2, PL["peg_d"] / 2
    prof = [(0, zt), (rt, zt), (rt, zt + 0.8), (rb, zt + 0.8 + (rb - rt)), (rb, zb), (rp, zb), (rp, zb + PL["peg_l"]), (0, zb + PL["peg_l"])]
    n = 48
    Vp, Fp = [], []
    for r_, z_ in prof:
        for t in np.linspace(0, 2 * np.pi, n, endpoint=False):
            Vp.append([sx + r_ * math.cos(t), sy + r_ * math.sin(t), z_])
    m_ = len(prof)
    for j in range(m_ - 1):
        for i in range(n):
            Fp.append([j * n + i, j * n + (i + 1) % n, (j + 1) * n + (i + 1) % n, (j + 1) * n + i])
    o = lib.mesh_poly(f"plunger_{k_}", Vp, Fp, "internals")
    bm = bmesh.new(); bm.from_mesh(o.data)
    bmesh.ops.remove_doubles(bm, verts=bm.verts, dist=1e-6)
    bmesh.ops.dissolve_degenerate(bm, edges=bm.edges, dist=1e-6)
    bmesh.ops.recalc_face_normals(bm, faces=bm.faces)
    bm.to_mesh(o.data); bm.free()
rep["sockets"] = {k_: dict(socket_z0=round(v, 3), plunger_length=round(v + K["plunger"]["peg_l"] - K["plunger"]["tip_z"], 2)) for k_, v in SOCKET_Z0.items()}
rep["front_posts"] = post_rep
rep["wheel_slot"] = dict(x=[-ox, ox], y=[round(wy0, 2), round(wy1, 2)])
rep["top"] = lib.topo(top)
rep["base"] = lib.topo(base)
for nm in [o.name for o in lib.collection("tools").objects]:
    lib.obj(nm).hide_set(True); lib.obj(nm).hide_render = True
for nm in ("shell_solid", "outer_dec"):
    lib.obj(nm).hide_set(True)
rep["time_s"] = round(time.time() - t0, 1)
json.dump(rep, open(lib.HERE + "/step5_report.json", "w"), indent=1, default=float)
print(json.dumps({k: rep[k] for k in ("spine", "keys", "sockets", "front_posts", "wheel_slot", "top", "base", "time_s")}, indent=1, default=float))
