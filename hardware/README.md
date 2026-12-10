# Hardware design files

## Printed parts (all four)

| Part | Print-ready STL (mm, print orientation) | Simulation mesh (m, body frame) | Volume |
|---|---|---|---|
| Body (base) | `print/stl/Standup_C3_R3_body.stl` | `model/source_r3d/meshes/body_r3.stl` | 24.65 cm^3 |
| Lid | `print/stl/Standup_C3_R3_lid.stl` | `model/source_r3d/meshes/lid_r3.stl` | 12.18 cm^3 |
| Middle link, revision R3d | `print/stl/Standup_C3_R3d_mid_link.stl` (also `print/Standup_C3_R3d_mid_link.stl`, the source model) | `model/source_r3d/meshes/mid_link_r3d.stl` | 5.24 cm^3 |
| Arm | `print/stl/Standup_C3_R3_arm.stl` | `model/source_r3d/meshes/arm_r3.stl` | 9.50 cm^3 |

The middle link exists as a real print mesh in all three places; the volumes agree to 0.01 cm^3. The convex hull
`model/collision_train/mid_link_hull.stl` is a simulation collision shape, not a print file.

## Provenance

| File | Source | Notes |
|---|---|---|
| `print/Standup_C3_R3d_X2D_Black_PLA.3mf` | owner's print project folder, file dated 2026-12-07 (3MF metadata: created 2026-12-08, Bambu Studio 02.09.02.62), copied byte-identical | Bambu Studio project with all four parts, the print profile and the sliced G-code for a Bambu Lab X2D. Its description reads "Four parts in black PLA, 0.16 mm, 5 walls, 25% gyroid. Build-plate supports on the R3d middle link." Designer and user fields are empty |
| `print/Standup_C3_R3d_mid_link.stl` | owner's "Source models" folder, dated 2026-12-05, copied byte-identical | Source model of the revised middle link |
| `print/stl/*.stl` | generated from the 3MF with `python3 tools/export_print_stl.py hardware/print/Standup_C3_R3d_X2D_Black_PLA.3mf hardware/print/stl` | Mesh data unchanged, converted to binary STL for slicers other than Bambu Studio |

This is the latest print project in the owner's files and its sliced weight (56.71 g) matches the weighed printed
parts (about 56 g, `docs/ASSUMPTIONS.md`), but the owner has not stated explicitly that this exact file produced the
parts on the demonstrated robot.

## Print settings (from `Metadata/project_settings.config` in the 3MF)

Printer Bambu Lab X2D, 0.4 mm nozzle; process "0.16mm Standard @BBL X2D" with these changes from the system
profile: wall loops 5, sparse infill 25 % gyroid, supports normal(auto) on the build plate only (enabled for the
middle link only), prime tower off. Layer height 0.16 mm (first layer 0.2 mm); top/bottom shells 6/4; line width
0.42 mm (outer wall 0.42, inner wall 0.45); filament Generic PLA @BBL X2D, nozzle 220 C, Textured PEI plate 55 C;
brim auto (5 mm); seam aligned. Slicer estimate: 56.71 g PLA, 19.01 m, 2 h 40 min for all four parts.

The earlier screenshots in `assets/slicer/` show the older two-colour R3 project reopened with default settings
(geometry only); the 3MF above supersedes them as the print reference.

## Not available

- Editable CAD (STEP or native parametric source) of the R3/R3d parts: not found in the owner's files (searched
  for STEP, STP, F3D, SLDPRT, IGES and SCAD; only a SCAD file of the earlier, different R2 design exists, which is
  not part of this robot).
- Fastener sizes and counts; exact products of the electronics modules, cable and supply (see docs/BUILD.md).
