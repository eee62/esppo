"""Step 4: section renders of the walled shell and the cell overlap volume (Boolean intersect, Manifold)."""
import sys
sys.path.insert(0, "/home/etanpong/mouse-shell/shell/blender")
import importlib, json
import bpy
import lib
importlib.reload(lib)
s = lib.obj("shell_solid"); s.hide_set(False); s.color = (0.72, 0.72, 0.76, 1)
I = lib.internals()
ints = [lib.obj(n) for n in ("int_battery", "int_board", "int_J3")]
for n, c in (("int_battery", (0.2, 0.5, 0.9)), ("int_board", (0.1, 0.6, 0.2)), ("int_J3", (0.9, 0.2, 0.2))):
    lib.obj(n).color = (*c, 1)
out = {}


def section(name, box):
    lib.remove(name)
    c = s.copy(); c.data = s.data.copy(); c.name = c.data.name = name
    lib.collection("work").objects.link(c)
    lib.boolean(c, lib.box_obj(name + "_cut", box, "tools"), "DIFFERENCE", "MANIFOLD")
    lib.obj(name + "_cut").hide_set(True)
    return c


sx = section("sec_x", [0.0, 80, -100, 100, -5, 80])        # keep x < 0: cut through the centre line
sy = section("sec_y", [-80, 80, 20.25, 100, -5, 80])       # keep y < 20.25: cut through the wheel
for o in (sx, sy):
    o.color = (0.72, 0.72, 0.76, 1)
lib.render(f"{lib.OUT}/step4_iso.png", "iso", [s], size=1000)
lib.render(f"{lib.OUT}/step4_section_x.png", "side_r", [sx] + ints, size=1100)
lib.render(f"{lib.OUT}/step4_section_y.png", "front", [sy] + ints, size=1100)
lib.VIEWS["inside"] = ((0.55, 0.35, 0.75), (0, 0, 1))
lib.render(f"{lib.OUT}/step4_inside.png", "inside", [sx], size=1100)
lib.render(f"{lib.OUT}/step4_bottom.png", "bottom", [s], size=1000)
# overlap volumes (cell resting on the ribs: contact only)
for n in ("int_battery", "int_board", "int_J3"):
    a = lib.obj(n)
    c = a.copy(); c.data = a.data.copy(); c.name = c.data.name = "ov_" + n
    lib.collection("tools").objects.link(c)
    lib.boolean(c, s, "INTERSECT", "MANIFOLD")
    out[n] = dict(overlap_mm3=round(abs(lib.topo(c)["volume_mm3"]), 4) if len(c.data.polygons) else 0.0)
    lib.remove(c.name)
sx.hide_set(True); sy.hide_set(True)
rep = json.load(open(lib.HERE + "/step4_report.json"))
rep["overlap"] = out
json.dump(rep, open(lib.HERE + "/step4_report.json", "w"), indent=1, default=float)
print(json.dumps(out))
