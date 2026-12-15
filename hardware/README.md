# Hardware design files

## Printed parts (all four, one file)

`print/standup_c3_r3d_all_parts.stl` holds all four parts in millimeters, already in print orientation and laid out
as one print plate (footprint 118 x 167 mm, every part on z = 0, no overlaps). Load it in any slicer and print; if
your slicer imports it as one object, split it into objects (parts) before slicing so settings apply per part.

| Part | Position on the plate | Simulation mesh (m, body frame) | Volume |
|---|---|---|---|
| Body (base) | back left, 72 x 52 x 28 mm | `model/source_r3d/meshes/body_r3.stl` | 24.65 cm^3 |
| Lid | centre left, 72 x 52 x 39.5 mm | `model/source_r3d/meshes/lid_r3.stl` | 12.18 cm^3 |
| Middle link, revision R3d | front left, 68 x 21 x 32.9 mm; needs build-plate supports | `model/source_r3d/meshes/mid_link_r3d.stl` | 5.24 cm^3 |
| Arm | right, 22 x 104 x 6.9 mm | `model/source_r3d/meshes/arm_r3.stl` | 9.50 cm^3 |

The volumes of the four parts in the STL agree with the simulation meshes to 0.01 cm^3. The convex hulls in
`model/collision_train/` are simulation collision shapes, not print files.

## Provenance

The STL is generated from the owner's Bambu Studio print project for a Bambu Lab X2D (file dated 2026-12-07; 3MF
metadata: created 2026-12-08, Bambu Studio 02.09.02.62; description "Four parts in black PLA, 0.16 mm, 5 walls, 25%
gyroid. Build-plate supports on the R3d middle link.") with
`python3 tools/export_print_stl.py Standup_C3_R3d_X2D_Black_PLA.3mf hardware/print/standup_c3_r3d_all_parts.stl`.
Mesh data are unchanged; each part keeps its position from the project's plate. The project file itself is not
published.

This is the latest print project in the owner's files and its sliced weight (56.71 g) matches the weighed printed
parts (about 56 g, `docs/ASSUMPTIONS.md`), but the owner has not stated explicitly that this exact file produced the
parts on the demonstrated robot.

## Print settings (from the owner's Bambu Studio project)

Printer Bambu Lab X2D, 0.4 mm nozzle; process "0.16mm Standard @BBL X2D" with these changes from the system
profile: wall loops 5, sparse infill 25 % gyroid, supports normal(auto) on the build plate only (enabled for the
middle link only), prime tower off. Layer height 0.16 mm (first layer 0.2 mm); top/bottom shells 6/4; line width
0.42 mm (outer wall 0.42, inner wall 0.45); filament Generic PLA @BBL X2D, nozzle 220 C, Textured PEI plate 55 C;
brim auto (5 mm); seam aligned. Slicer estimate: 56.71 g PLA, 19.01 m, 2 h 40 min for all four parts.

The earlier screenshots in `assets/slicer/` show the older two-colour R3 project reopened with default settings
(geometry only); the settings above supersede them as the print reference.

## Not available

- Editable CAD (STEP or native parametric source) of the R3/R3d parts: not found in the owner's files (searched
  for STEP, STP, F3D, SLDPRT, IGES and SCAD; only a SCAD file of the earlier, different R2 design exists, which is
  not part of this robot).
- Fastener sizes and counts; exact products of the electronics modules, cable and supply (see docs/BUILD.md).
