# Blender build of the shell from the reference mouse STL

The shell is rebuilt in Blender 5.3 with mesh operations only (no CadQuery, no STEP files). Its outer shape follows `reference/Mini Computer Mouse_2.stl`, scaled 2.79×. The fixed internals come from `shell_model.py` and the board file:
- board 60.05 × 58.05 mm;
- cell 60 × 90 × 6 mm;
- J3 (the tallest part) to z 23.64;
- switches, holes and wheel as in `shell_model.py`.

**Deliverables:** `export/top.stl` and `export/base.stl`, split at z 6. Each is one watertight shell.

## Run

Blender must be running with the Blender MCP add-on listening on localhost:9876. `bl.py file.py` sends a script to it. Run the steps in order:

```
python3 internals.py              # internals.json from shell_model.py + the PCB file (no CadQuery)
./bl.py step1_import.py           # import, repair, decimate to 100k faces
./bl.py step1_place.py            # scale 2.79, placement search (~25 min) -> placement.json
./bl.py step1_render.py
./bl.py step2_clean.py            # cleaned outer surface, SDF grid nodes (~30 min)
./bl.py step3_check.py            # renders, silhouettes, bottom-edge / bowl-rim radii
./bl.py step4_walls.py            # Solidify wall, floor, webs + wall / web checks
./bl.py step4_render.py
./bl.py step5_parts.py            # split, keys, hinges, sockets, bosses, openings (~5 min)
./bl.py step5_fix_render.py
./bl.py step6_checks.py           # checks -> checks_blender.json
./bl.py step7_compare.py          # silhouettes vs the reference, overlay views
./bl.py step8_export.py           # top decimated below 50 MB, then rerun step6_checks.py
./bl.py step8_write.py            # STL export + re-import check
```

Peak Blender memory was about 5 GB. Only one heavy job runs at a time.

## How it is built

1. **Reference.** The STL is repaired (it was already closed; one duplicate vertex was welded) and decimated to 100,000 faces.
   - **Scale:** 2.79×, giving 139.50 × 89.65 × 49.67 mm.
   - **Placement:** the reference's centre key seam sits at x +4.13, so SW_L1 and SW_R1 are each under their own key.
   - **Limiting point:** the cell's rear bottom corner. It is 2.12 mm inside the skirt outline, 0.62 mm clear of the wall.
2. **Cleaned outer surface.** Built with geometry-node SDF grid nodes (OpenVDB, 0.2 mm voxels):
   - the reference's wheel, well, small button and centre seam are replaced by biharmonic patches of the surrounding surface;
   - seams, side lines, lettering and texture are removed by a 3 mm closing; embossed marks by a 3 mm opening;
   - a bowl is scooped around the real wheel. Its floor is at z 34.867, so the tyre is 3.0 mm proud. It is open at the front, which removes the ridge that was there.
3. **Bottom, skirt and rounding.**
   - The bottom 6 mm is a straight skirt (the plan envelope, extruded), its top edge rolled on 3 mm. It stands 1–2 mm proud of the body, like the reference's lip.
   - The bottom edge has a 0.5 mm round.
   - Every other convex edge is rounded to at least 3 mm; the bowl rim measures at least 3.9 mm.
4. **Wall and webs.**
   - The wall is a Solidify modifier: 1.5 mm inward, even thickness. The 1.5 mm floor is taken from the cleaned solid.
   - Webs, 1.5 mm thick: four ribs under the cell, plus stops at its ends and sides.
5. **Split and features.** The shell is split at z 6. Features are joined with Boolean modifiers (Manifold solver).
   - **Keys:** 0.6 mm slots, with relief holes at the hinge ends. Living hinges at y 10 leave 1.0 mm of skin. A fixed spine runs around the bowl.
   - **Plunger sockets:** under each key, on the switch axis.
   - **Board bosses H1–H4:** H1/H2 stop 2.0 mm under the keys and are tied to the side wall by a rib.
   - **Rear cover bosses**, and base columns with countersinks.
   - **USB-C:** a 13.15 × 7.3 stadium opening in the left wall, on J5.
   - **Wheel:** a slot through the bowl floor, brackets with axle seats.
6. **Checks.** Everything is measured on the exported meshes. Results are in `checks_blender.json`.
7. **Comparison.** Top, side and front views of the assembly, with the reference's silhouette outline in red (`out/step7_overlay_*.png`). The overlap scores are below.
8. **Export.** The top is decimated to 908,120 triangles, so the STL is under 50 MB. Its largest deviation from the full mesh is 0.001 mm, and the checks were rerun on it.

## Results

| Check | Result |
|---|---|
| Watertight | `top` and `base`: one closed shell each, 0 boundary / non-manifold edges. Both STLs re-imported and checked. |
| Wall ≥ 1.5 mm | **Pass.** 110,045 samples along the inward normal. Min 1.495 (mesh tolerance), none below 1.5. Excluded: 2,563 within 0.75 mm of a cut rim, 4,865 at the split, 2,024 in openings. Floor 1.500. |
| Living hinges | 1.001 mm min (1.0 by design) |
| Webs ≥ 1.2 mm | **Pass.** Ribs, stops and post ribs 1.5; brackets 1.6; boss walls 1.55. Between openings, min 3.37 (slots to the outline); slots to the wheel slot 5.15. |
| Overlap with board, cell, J3 | **0.000 mm³.** Also 0 for the switches, wheel and plungers, and between top and base (17 pairs). The cell rests on the ribs. |
| Board components | None in material. Closest: J_RADAR1, 1.25 mm from the top. Board 3.84, J3 2.98 from the wall. |
| Screws | All six reach their bosses. Engagement: H1/H2 4.9 (M2.5 × 20 flat head), H3/H4 4.4 (M2.5 × 6 pan head), rear 6.0 (M2.5 × 20 flat head). Pilot walls ≥ 1.549, except **H2: 1.48 at the screw tip** (see below). |
| Front posts | 2.0 mm vertical gap to the key underside (H1 top z 22.78, H2 24.47) |
| Silhouette vs reference | IoU **top 0.987, side 0.979, front 0.992.** Side differences: removed wheel and button 53.1 mm², straight skirt 37.9 mm², nose/rear rounding 2.7 mm², elsewhere 16.6 mm² (a ~0.08 mm band). |

## Deviations and notes

- **H2 pilot wall: 1.48 mm** over the top 0.2 mm of the thread (z 19.8), on the side toward the key edge.
  - **Why:** there the boss top follows the key underside 2.0 mm below it, to leave room for key travel.
  - **Elsewhere:** ≥ 1.549, with full engagement.
- **Cut rims are not rounded.** The 0.6 mm slots, the relief holes, the wheel slot, the USB-C opening and the countersinks have sharp rims. A 2.1 mm round would close a 0.6 mm slot.
- **Square key corners at the centre slot.** The two corners where the keys meet the centre slot are square. Rounding them would leave a pointed tooth of fixed material between the two slots. The outer front corners and the spine corner are R2.
- **Plungers (not exported).** They are modelled for the checks only: Ø4.5 body, tip 0.2 mm above the actuator. Lengths: SW_L1 15.45 mm, SW_R1 16.13 mm.
- **The wheel is not exported.** It sits as in `shell_model.py`: Ø20 × 8 at (0, 20.25, 27.867).
- **Overlay views are renders.** Blender's viewport screenshot returned 1 × 1 images (its window was not drawn on screen). So the top, side and front views are Workbench renders, with the reference outline ray-cast on the same pixel grid.
- **Large files are not in git.** `out/shell_work.blend` (~200 MB) and the full-resolution top are local only.
