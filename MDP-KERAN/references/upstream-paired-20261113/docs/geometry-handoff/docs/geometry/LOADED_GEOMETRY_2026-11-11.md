# Measured carried pallet and Point B references — 11 November 2026

## Evidence and scope

Ruijun ran the manual characterisation sequence on the Ubuntu 26.04 ARM64 / ROS 2 Lyrical / Gazebo Sim 10.5 reference VM, ROS_DOMAIN_ID=34. The operator reported success and pasted the complete generated `Group17_Loaded_Geometry.json` into the project chat. [The measurement JSON](loaded_geometry_measurement_2026-11-11.json) preserves those supplied fields and numeric values, with whitespace compacted. It was not downloaded directly from the VM. Gazebo pose queries have six-decimal output precision; additional arithmetic digits do not imply greater measurement accuracy.

The diagnostic's model reference is `4350449092ef54176515e9fea897b080d69cf59f`; that metadata does not independently hash the source loaded by the live process. The tool was supplied by geometry-handoff commit `c6710af71cf378407c49ad1d0321544ebae73aef`. This test used controlled straight insertion and the existing lift interface. It does not certify the submitted visual docking controller or an autonomous pickup/transfer mission.

## Measured result

All positions are metres in the stated frame; angles are radians.

| Quantity | Value |
|---|---:|
| Vehicle world X / Y / yaw | 0.876087 / 0 / 0 |
| Pallet world X / Y / bottom Z | 1.550000 / 0 / 0.080999 |
| Pallet origin relative to `base_footprint` | (0.673913, 0, 0.080999) |
| Pallet relative yaw | 0 |
| Derived fork-tip insertion beyond entry face | 0.526087 |
| Loaded X extent in `base_footprint` | [-0.750000, 0.973913] |
| Loaded Y extent in `base_footprint` | [-0.400000, 0.400000] |
| Loaded length / width | 1.723913 / 0.800000 |
| Circle radius centred on `base_footprint`, before margins | 1.052856368 |

The complete footprint polygon is in the measurement JSON. The reported pallet bottom is approximately **81 mm above the ground**. A 0.10 m lift displacement does not imply a 0.10 m pallet-bottom height: in the model the lifted fork surface is 0.191 m and the pocket ceiling is 0.110 m above the pallet bottom, giving a supporting bottom height of approximately 0.081 m.

**Planning implication:** the previously reviewed 1.03 m radius is 0.022856 m smaller than this loaded physical projection, even before localisation/tracking and grid margins. Keep unloaded and loaded geometry distinct. Keran must use the measured loaded hull, or a suitably conservative enclosing radius with explicit margins, and recheck known-free coverage and reachability. This evidence does not justify shrinking inflation to make a blocked route pass. It also does not establish the maximum envelope if the pallet later shifts or rotates.

## Point B reference poses

The desired deposited pallet origin remains **world (0,-1,0), yaw 0**. Vehicle-base targets use the actual carried offset above, rather than the earlier illustrative 0.65 m offset.

| Phase | World X | World Y | World yaw | Current map X | Current map Y | Current map yaw |
|---|---:|---:|---:|---:|---:|---:|
| Pre-placement, 0.30 m before placement | -0.973913 | -1.000000 | 0 | -0.973915334 | -0.999372679 | approximately 0 |
| Placement | -0.673913 | -1.000000 | 0 | -0.673915334 | -0.999372679 | approximately 0 |
| After reverse withdrawal of 0.70 m | -1.373913 | -1.000000 | 0 | -1.373915334 | -0.999372679 | approximately 0 |

Map values are a **snapshot**, not approved navigation goals. At simulation stamp **7025.859 s**, the inferred world-to-map XY/yaw transform was approximately `(-0.000002334, +0.000627321, 0)`. It comes from sequential stationary world poses and the latest TF. Refresh it after SLAM corrections, map reloads or scene changes. In a different scene, recompute from that scene's destination and observed carried-pallet pose; do not hardcode these B coordinates into production navigation.

The planar composition of the placement base and measured carried offset reconstructs the desired pallet centre (0,-1) and yaw 0. Lowering changes the pallet's vertical offset, so these are planar vehicle references rather than a full rigid 3D placement constraint.

## Derived space checks

The placement loaded bounds are world X [-1.423913,0.300000], Y [-1.400000,-0.600000]. Their planar separations from the reference front wall, side wall and low box are approximately 2.65 m, 3.55 m and 2.1225 m. After the proposed straight 0.70 m reverse withdrawal, the unloaded bounds would be X [-2.123913,-0.473913], Y [-1.375,-0.625], leaving approximately **0.173913 m** between fork tips and the deposited pallet entry face.

These are calculations for the final arrangement and proposed straight withdrawal. They do not demonstrate a navigable route to B, the turning sweep, actual lowering/withdrawal, retention during transport or placement accuracy. [Derived checks](loaded_geometry_derived_checks_2026-11-11.json) record the recomputed values separately from the supplied measurement.

## Concrete handoff

- **Keran:** use the loaded footprint and current-map candidate base poses; validate the route and final heading with appropriate planning margins. Treat the snapshot as a test input, not an accepted saved-map goal.
- **Sushma:** establish known-free map coverage along the loaded approach and withdrawal areas, save the map revision, and verify the current coordinate relationship.
- **Imi:** use the fork/base geometry to validate alignment and insertion; verify pickup after lifting. Marker detection alone cannot certify pickup. The green B zone has no detection marker, so the destination localisation/placement method required by the proposal still needs implementation and validation.
- **Perth:** connect live navigation/docking/insertion/lift verification and transport/place/withdraw stages, including velocity handover, stage-specific feedback and failure handling.
- **Ruijun:** the current-fixture scene/geometry handoff is supplied. Live module integration, loaded navigation and placement/withdrawal tests remain ongoing.

The three-world evaluation and MDP-versus-A* uncertainty experiment are separate project work. This diagnostic does not alter that plan or certify the unknown-environment mission.
