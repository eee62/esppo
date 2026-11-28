"""Step 5b: drop zero-area loose shells left by the Booleans (top / base), recheck, render both parts."""
import sys
sys.path.insert(0, "/home/etanpong/mouse-shell/shell/blender")
import importlib, json
import bmesh, bpy
import numpy as np
import lib
importlib.reload(lib)
rep = json.load(open(lib.HERE + "/step5_report.json"))
for nm in ("top", "base"):
    o = lib.obj(nm)
    bm = bmesh.new(); bm.from_mesh(o.data); bm.faces.ensure_lookup_table()
    seen = np.zeros(len(bm.faces), bool); dropped = []
    for f in bm.faces:
        if seen[f.index]:
            continue
        stack = [f]; seen[f.index] = True; idx = []
        while stack:
            g = stack.pop(); idx.append(g)
            for e in g.edges:
                for h in e.link_faces:
                    if not seen[h.index]:
                        seen[h.index] = True; stack.append(h)
        area = sum(g.calc_area() for g in idx)
        if len(idx) < 50:                    # slivers from the Booleans (the real part has ~10^6 faces)
            dropped.append(dict(faces=len(idx), area_mm2=round(area, 6)))
            bmesh.ops.delete(bm, geom=idx, context="FACES")
    bmesh.ops.delete(bm, geom=[v for v in bm.verts if not v.link_faces], context="VERTS")
    bm.to_mesh(o.data); bm.free(); o.data.update()
    rep[nm] = lib.topo(o)
    rep[nm]["dropped_degenerate_shells"] = dropped
    v = lib.verts(o)
    rep[nm]["bbox"] = [v.min(0).round(3).tolist(), v.max(0).round(3).tolist()]
json.dump(rep, open(lib.HERE + "/step5_report.json", "w"), indent=1, default=float)
top, base = lib.obj("top"), lib.obj("base")
top.color = (0.72, 0.72, 0.76, 1); base.color = (0.18, 0.18, 0.2, 1)
for o in (top, base):
    o.hide_set(False); o.hide_render = False
lib.VIEWS["under"] = ((0.35, 0.3, -0.9), (0, 1, 0))
for v in ("iso", "iso_r", "top", "side", "front"):
    lib.render(f"{lib.OUT}/step5_{v}.png", v, [top, base], size=1000)
lib.render(f"{lib.OUT}/step5_top_under.png", "under", [top], size=1000)
lib.render(f"{lib.OUT}/step5_base.png", "iso", [base], size=1000)
lib.render(f"{lib.OUT}/step5_base_bottom.png", "bottom", [base], size=1000)
lib.render(f"{lib.OUT}/step5_usb.png", "side", [top, base], size=900, center=(-40, 30, 17), extent=34)
lib.render(f"{lib.OUT}/step5_keys.png", "iso", [top], size=1000, center=(0, 30, 35), extent=80)
print(json.dumps({k: rep[k] for k in ("top", "base")}, indent=1, default=float))
