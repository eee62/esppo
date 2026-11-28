"""Step 8 (part 2): write top / base (and the full-resolution top, kept out of git) as binary STL, re-import each
file and check it: watertight, one shell, triangle count, volume, size, bytes."""
import sys
sys.path.insert(0, "/home/etanpong/mouse-shell/shell/blender")
import importlib, json, os
import bpy
import lib
importlib.reload(lib)
EXP = os.path.join(lib.HERE, "export")
os.makedirs(EXP, exist_ok=True)
rep = json.load(open(lib.HERE + "/step8_report.json"))
files = {"top": os.path.join(EXP, "top.stl"), "base": os.path.join(EXP, "base.stl"),
         "top_full": os.path.join(lib.OUT, "top_full_res.stl")}
out = {}
for nm, path in files.items():
    o = lib.obj(nm)
    hidden = o.hide_get(); o.hide_set(False)
    lib.export_stl(o, path)
    o.hide_set(hidden)
    chk = lib.import_stl(path, "_chk_" + nm, "tools")
    t = lib.topo(chk)
    v = lib.verts(chk)
    out[nm] = dict(file=os.path.relpath(path, lib.SHELL), bytes=os.path.getsize(path), triangles=t["faces"], shells=t["shells"],
                   watertight=t["watertight"], nonmanifold_edges=t["nonmanifold_edges"], boundary_edges=t["boundary_edges"],
                   volume_cm3=round(t["volume_mm3"] / 1000, 3), size_mm=(v.max(0) - v.min(0)).round(2).tolist(),
                   z_range=[round(float(v[:, 2].min()), 3), round(float(v[:, 2].max()), 3)])
    lib.remove("_chk_" + nm)
rep["stl"] = out
json.dump(rep, open(lib.HERE + "/step8_report.json", "w"), indent=1, default=float)
c = json.load(open(lib.HERE + "/checks_blender.json"))
c["screws"]["notes"] = ("H2: radial pilot wall 1.48 mm only at z 19.8 (the top 0.2 mm of the thread, the screw tip), toward "
                        "the key edge (+x +y): the boss top there follows the key underside 2.0 mm below it (key travel). "
                        "Everywhere else >= 1.549 mm; engagement 4.9 mm. All six screws reach their bosses.")
c["checked_meshes"] = "the exported meshes (top decimated to 908,120 triangles, base as built)"
c["stl"] = out
json.dump(c, open(lib.HERE + "/checks_blender.json", "w"), indent=1, default=float)
print(json.dumps(out, indent=1))
