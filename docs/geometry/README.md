# Group 17 — Forklift geometry and docking handoff

Prepared 11 November 2026. All distances are metres and angles are radians unless stated otherwise.

This handoff contains a pinned audit of the exported simulation model and subsequent operator-run geometry checks on the reference VM. The static audit sends no commands; the separate manual characterisation performs controlled insertion and lifting. These records do not approve a navigation route, certify global map alignment or change the project plan.

The STL model assets are already in [the simulation mesh directory](../../src/group17_forklift/meshes/). The [model generator](../../src/group17_forklift/tools/model.py) and [robot parameters](../../src/group17_forklift/config/robot_parameters.json) define their assembly and collision geometry.

## Source and verification

- Repository: [Wasam-Ma/Group17-Forklift](https://github.com/Wasam-Ma/Group17-Forklift).
- Model: `main` at `4350449092ef54176515e9fea897b080d69cf59f`.
- Candidate definitions: `mdp` at `826815ce2a9b41e3b05a380a00b914432ada979c`.
- `tools/model.py`, `config/robot_parameters.json`, and all eight STL files were checked against their GitHub Git-blob hashes. The local model used for this audit matches those pinned files.
- Visual STL vertices and generated URDF collision primitives were transformed into `base_footprint` before computing bounds. The full caster swivel sweep fits inside the stated unloaded rectangular envelope.
- Full numeric results and source hashes are in [geometry_report.json](geometry_report.json). [source_snapshot.json](source_snapshot.json) records the pinned source and candidate definitions.

## Shared coordinate convention

`base_footprint` is at the ground projection of the midpoint between the drive wheels. ROS +X is forward, +Y is left and +Z is up. `base_link` is 0.20 m above `base_footprint`.

The CAD model uses +Y forward. CAD coordinates must be converted before use in ROS. For a CAD point `(X,Y,Z)` in millimetres, its coordinates relative to `base_link` are `((Y+350)/1000, -(X-220)/1000, (Z-200)/1000)`. Add 0.20 m to Z for coordinates relative to `base_footprint`.

`world` in the generated Gazebo scene and SLAM `map` are separate frames. Neither matching axis labels nor RViz annotations establishes their alignment. Record the robot's actual simultaneous poses in both frames and verify the transform before publishing a map goal.

## Unloaded vehicle envelope

| Quantity | Reviewed value |
|---|---:|
| Rearmost X, including all projected structure | -0.750 |
| Foremost X, at the fork tips | +0.900 |
| Rightmost Y | -0.375 |
| Leftmost Y | +0.375 |
| Overall length, including forks | 1.650 |
| Overall width, including drive wheels | 0.750 |
| Drive-wheel radius / centre separation | 0.200 / 0.600 |
| Rectangle-enclosing circle radius, centred on `base_footprint`, with no tracking margin | 0.975 |

A conservative rectangle in `base_footprint` is `[[-0.750,-0.375],[0.900,-0.375],[0.900,0.375],[-0.750,0.375]]`. It intentionally includes empty space between the forks and around the front corners. Its enclosing circle is also conservative.

Keran's current 1.03 m radius encloses this reviewed unloaded rectangle. Its remaining margin is about 0.055 m relative to that rectangle's corner radius. The audit does **not** establish that this margin is sufficient for localisation or tracking error. Do not lower it just to make a blocked goal pass. Known-free map coverage remains a separate requirement.

The earlier hand sketch reportedly used 0.790 m overall width. The currently exported meshes and collision model use approximately 0.750 m. Use the pinned exported model for these simulation tests and explicitly resolve that discrepancy before applying an intended CAD/physical width.

## Measured loaded vehicle envelope

The operator completed a manual insertion/lift characterisation on 11 November. The pallet origin was measured at `(0.673913,0,0.080999)` relative to `base_footprint`, with relative yaw 0. Its bottom was approximately 81 mm above ground. Combining this pose with the reviewed vehicle geometry gives loaded bounds **X [-0.750000,0.973913], Y [-0.400000,0.400000]**, or **1.723913 × 0.800000 m**. The complete polygon is in [the measurement JSON](loaded_geometry_measurement_2026-11-11.json).

The centred enclosing-circle radius is **1.052856368 m before planning margins**. A 1.03 m transport radius would not enclose this loaded projection; its shortfall is approximately 22.9 mm before localisation/tracking and grid margins. Route acceptance and margin selection remain pending. This is one stationary carried-pallet pose, not a demonstrated bound for every possible shifted/rotated load.

See [the measurement and handoff notes](LOADED_GEOMETRY_2026-11-11.md) for provenance, independently recomputed geometry, current-world B base references and the timestamped map conversion. This manual test does not certify the visual docking controller or autonomous transfer.

## Forks, pallet and marker

| Quantity | Reviewed value |
|---|---:|
| Fork tips relative to base | X = +0.900 |
| Fork-carriage origin relative to base at zero lift | (0.350, 0, 0.066) |
| Each fork tine: length × width × thickness | 0.550 × 0.080 × 0.025 |
| Fork centre lines | Y = ±0.180 |
| Fork upper surface at zero lift | Z = 0.091 |
| Lift displacement range | 0.000–0.400 |
| Fork upper surface at maximum commanded lift | Z = 0.491 |
| Pallet: length along entry direction × width × height | 0.600 × 0.800 × 0.140 |
| Initial pallet model pose in Gazebo `world` | (1.550, 0, 0.003), yaw 0 |
| Initial entry plane | world X = 1.250 |
| Pocket centre lines in pallet coordinates | Y = ±0.180 |
| Each pocket width / vertical opening | 0.180 / Z = 0.020–0.110 relative to pallet |
| Nominal lateral clearance on each side of a centred fork | 0.050 before any error margin |
| Marker dictionary / ID / black-square side | DICT_4X4_50 / 17 / 0.100 |
| Marker centre in pallet coordinates | (-0.302, 0, 0.070) |

The 0.100 m marker size is the outer black square, including its black border. The surrounding white quiet zone is larger, approximately 0.1333 m overall. The pallet may settle from its initial 0.003 m spawn height; use the current pose during live measurement.

The marker is centred between the two pockets, rather than at either pocket centre. Imi should transform the measured marker pose into the carriage/base frame and use the known marker-to-entry relationship.

## Pre-docking goal review

For an entry point `(xe,ye)`, approach heading `theta`, and positive fork-tip gap `g`, the nominal base goal is:

`(xb,yb) = (xe,ye) - (0.900 + g) * (cos(theta),sin(theta))`.

The base goal and the pallet/marker pose are different quantities. The following calculations apply **only if Gazebo world and map have been verified to align**:

| Existing candidate | Base X | Fork-tip X | Gap to entry X = 1.250 | Decision |
|---|---:|---:|---:|---|
| A | 0.550 | 1.450 | -0.200 | Already 0.200 m beyond the entry plane; not an approved ordinary navigation stop |
| B | 0.250 | 1.150 | +0.100 | Has a nominal gap, but map reachability and docking capture are unconfirmed |

The candidate named B is a pre-docking candidate. It is **not** the transport destination Point B.

For static discussion, choosing a nominal 0.200 m gap gives a **world-frame candidate** base pose `(0.150,0,0)`. This is a derived example, not a command to drive there. A later manual check near world X=0.1484 observed static Camera 2 detection, as documented below. Known-free route/footprint acceptance, pose accuracy and docking capture remain unconfirmed. The earlier saved-map checks reject the existing candidates; this document does not override that result.

Keran's current final navigation tolerances are 0.080 m position and 0.100 rad yaw. They are handover tolerances, not insertion tolerances. For scale, the yaw alone can shift a point 0.900 m ahead by about 0.090 m; combined with lateral base error this can exceed the nominal 0.050 m pocket side clearance. Imi's alignment phase must correct those errors before insertion.

## Camera 2 loses a complete marker view during deep insertion

At zero lift, Camera 2 is at `(0.340,0,0.116)` relative to `base_footprint`, pointing forward with zero pitch. It moves with the carriage. The initial marker centre is world `(1.248,0,0.073)`.

With the configured 70-degree horizontal field of view and 320×240 image, a centred, unobstructed marker needs approximately:

- 0.177 m forward camera-to-marker distance to fit the full black square vertically;
- 0.209 m to fit the complete white quiet zone vertically.

These are ideal geometric limits at the initial pallet height. They are not measured detection guarantees; lighting, image resolution, pose, settling and occlusion can require more distance.

For illustration, inserting the fork tips 0.550 m beyond the entry plane would put the base at world X = 0.900. Camera 2 would then be only about 0.008 m in front of the marker plane, inside the configured 0.020 m near clipping distance. That illustrative position is not an approved insertion target.

Therefore continuous complete-marker tracking cannot be assumed through the whole insertion stroke. Agree and test either:

1. visual alignment followed by a separately enabled, short, bounded insertion phase using the last validated pose, current odometry and explicit displacement/time limits; or
2. a revised sensing arrangement that retains the required view.

An unexpected loss or stale observation during visual alignment must still stop motion. Do not simply disable the loss check. If a bounded insertion phase is used, its entry conditions, limits, failure behaviour and completion signal need live validation. `pickup_ok` must independently verify pickup after lifting, rather than follow marker visibility alone.

## Handoff and outstanding confirmations

| Owner | Next confirmation |
|---|---|
| Ruijun | Current-fixture scene and measured geometry are supplied; continue the common integration, loaded navigation and placement/withdrawal tests |
| Sushma | Verify world/map relationship and actual robot start; expand known-free coverage around the whole approach footprint and save the map revision |
| Keran | Validate a reachable base stopping pose and approach corridor using that map; finish yaw alignment and publish fresh `docking_ready` after releasing velocity control |
| Imi | Test Camera 2 visibility/pose at the agreed stop; specify alignment and insertion phases, realistic tolerances and independent pickup verification |
| Perth | Wire the current-route handover, docking activation and live completion/failure signals; prevent overlapping navigation/docking velocity ownership |

The unfilled or unapproved fields in [target_confirmation.json](target_confirmation.json) remain pending joint confirmation. The physical transport destination Point B is defined in [DROPOFF_B.md](DROPOFF_B.md), with machine-readable data in [dropoff_B_definition.json](dropoff_B_definition.json) and a [visual-only Gazebo zone](dropoff_B_zone.sdf). The measured carried-pallet offset, loaded footprint and derived vehicle/world/map-snapshot references are now supplied. Navigation routes and autonomous placement/withdrawal still require live validation; approved map goals remain unset. The green B zone is not an ArUco destination detector.

The reference VM's static Camera 2 detection and measured range discrepancy are recorded in [the live check](LIVE_CHECK_2026-11-11.md).

## Reproduce the geometry audit

No ROS packages are needed for the audit itself. Point `--share` at the source or installed package directory containing `config`, `tools` and `meshes`:

```bash
cd docs/geometry
python3 audit_geometry.py --share "$HOME/Group17_Forklift_Imi_Test/src/group17_forklift"
```

The audit refuses changed model/parameter/mesh files. A later legitimate model revision requires a new pinned audit, rather than bypassing the hash checks. Outputs describe source geometry; they do not prove that a currently running Gazebo process loaded that revision.

For live alignment, keep the robot stationary and use a terminal with the same ROS setup and `ROS_DOMAIN_ID` as the running SLAM stack:

```bash
timeout 10s ros2 run tf2_ros tf2_echo map base_footprint
```

Record the simultaneous Gazebo-world robot pose from the model's Pose panel, checking the base-frame convention. A single pair supplies an initial planar transform estimate; verify with a second translated/rotated observation. `map -> base_footprint` alone does not prove world/map alignment. Do not publish the provisional goals until this check and the route checks pass.

