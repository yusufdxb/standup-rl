# Standup C3 R3d MuJoCo model

Open `standup_c3_r3d.xml` with the adjacent `meshes/` folder intact. The model has a floating chassis, two passive hinges and a floor. The moving middle link uses the replacement `Standup_C3_R3d_mid_link.stl`.

## Geometry and assembly

- `Standup_C3_R3_assembly_all_components.stl` provides the reference pose and hardware shells. It separates into 39 shells. Four are the original printed parts, and the other 35 are grouped into chassis, middle-link and arm visuals by their apparent attachment to the stationary servo cases or moving horns. Hardware grouping is inferred from shape and position.
- `Standup_C3_R3_X2D_PLA(1).3mf` identifies the body, lid, original middle link and arm. Its build transforms place parts on a print plate. A rigid registration of each part's raw mesh to its assembly shell gave maximum vertex errors below 0.00002 mm.
- The following formulas map the respective raw 3MF mesh coordinates `(x, y, z)` in millimeters into assembly coordinates. Body `(x+36, y+26, z)`, lid `(x+36, y+26, z+28)`, original link `(z+12.3, y+26, 76.6−x)`, arm `(x+34.2, 8.6−z, y+138.85)`.
- Registration of the raw R3d STL to the original 3MF middle link used the unchanged vertices. A search over right-handed orthogonal axis permutations and translations found the identity rotation and offset `(-35, -10.9, 0)` mm. At that alignment, 564 of 768 replacement vertices matched original-link vertices within 0.00005 mm. Composing the transforms places the R3d STL at `(z+12.3, y+15.1, 111.6−x)` in assembly millimeters. The replacement shrinks the low-Z end of the assembled link by 2 mm. The original link is an alignment reference and is absent from the XML and mesh folder.
- Mesh assets use meters and are expressed in their owning body frames. From assembly millimeters, the default world pose subtracts `(36, 26, 0)`, converts to meters and raises the chassis by 1 mm above the floor. Body axes are parallel to the assembly axes at the reference pose.

## Joint evidence

- **Chassis to middle link.** Two coaxial cylindrical hardware shells give an X-parallel line at `Y=26.0, Z=54.1` mm. The hinge origin is `(16.8, 26.0, 54.1)` mm on the modeled horn face. In the chassis frame this is `(-0.0192, 0, 0.0541)` m.
- **Middle link to arm.** The second pair gives a Y-parallel line at `X=34.2, Z=99.1` mm. The hinge origin is `(34.2, 8.6, 99.1)` mm on the modeled arm-side horn face. In the middle-link frame this is `(0.0174, -0.0174, 0.045)` m.
- Each pair fits coaxial circles with radii 5.9 and 3.6 mm and radial residuals under 0.00001 mm in the tessellated CAD. Points along each axis were chosen at mating faces. The two axes are perpendicular. Positive X and Y follow the MJCF right-hand convention. The CAD pose defines zero for both hinges. Physical servo neutral, command direction and mechanical travel are unknown.

## Physics and remaining uncertainties

- Inertias come from the closed printed shells at a uniform solid-PLA density of 1,240 kg/m³. The estimates are 45.67 g for body and lid together, 6.50 g for the R3d link and 11.78 g for the arm. Actual print infill and hardware masses will change the mass distribution. Servo, PCB and fastener shells are display-only and contribute no mass.
- Printed parts use one convex hull each for ground contact. Robot self-contact is disabled. Convex hulls bridge concavities, so this model cannot verify the redesigned link's lid clearance. [MuJoCo collision documentation](https://mujoco.readthedocs.io/en/stable/computation/index.html#collision-detection)
- Friction and hinge damping are simulation placeholders. The hinges have no travel limits or actuators because the source files do not specify verified travel, neutral or servo behavior. The model supports geometry and kinematics inspection. Policy training that depends on servo behavior or collision clearance needs calibrated dynamics, limits and self-contact.

## Validation

MuJoCo 4.1.0 loaded all seven mesh assets. The four compiled printed meshes matched their expected reference-pose vertices to within 0.00001 mm in both directions. Both hinges moved about their fitted centerlines for a +0.17 rad perturbation. A 2,000-step passive run at a 1 ms timestep produced floor contact, finite state and zero simulator warnings.

With the MuJoCo Python package installed, open the viewer from this folder with `python -m mujoco.viewer --mjcf standup_c3_r3d.xml`.
