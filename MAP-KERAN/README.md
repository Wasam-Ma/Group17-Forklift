# Group 17: three Gazebo acceptance worlds

Prepared by Keran/Kieran, 19 November 2026. Target: **ROS 2 Jazzy / Gazebo Harmonic**.

Three deterministic **10 x 10 m clear-interior** worlds implement the project's open-room, static-obstacle and cluttered evaluations. The robot, pallet, mission coordinates, sensors, controllers, walls and marker definitions are identical across all three. Only the obstacle arrangement changes. Robot meshes, collision geometry, pallet pockets and physics parameters are copied unchanged from the pinned team model; see `config/provenance.json`.

| Scene | Interior obstacles | Intended check |
|---|---:|---|
| `01_open` | 0 | Obstacle-free MVP, interfaces and full transfer baseline |
| `02_static_obstacles` | 3 | A central rack blocks the direct loaded route; detour and online replanning |
| `03_cluttered` | 11 | Staggered storage blocks the western loaded corridor; use the eastern route, with more occlusion and route choices |

![Three world layouts](previews/three_worlds_overview.png)

## Start one scene

No build of the team package is required. The runner uses the bundled unchanged robot generator and meshes, plus installed ROS/Gazebo dependencies: `ros_gz_sim`, `ros_gz_bridge`, `gz_ros2_control`, `robot_state_publisher`, `controller_manager`, `diff_drive_controller`, `joint_state_broadcaster`, and `joint_trajectory_controller`.

From this directory:

```bash
bash run_scene.sh 01_open
```

Select `02_static_obstacles` or `03_cluttered` instead for the other worlds. Run **one scene at a time**; Ctrl+C stops it. The same command supports headless execution:

```bash
bash run_scene.sh 03_cluttered --headless --domain 219 --seed 17001
```

The default ROS domain is **219**, independently of the caller's current domain. Every invocation creates a fresh Gazebo partition and prints it. `--partition NAME` sets an explicit partition when another Gazebo-side tool needs to join. A discovery probe refuses an already populated ROS domain. Start this simulator first, then source the intended integration overlay and start the required localisation/vision/navigation modules in the **same ROS domain**. Do not also start an integration launch that creates a second simulator, robot or controller stack.

The runner starts **simulation, the actual empty forklift, drive/lift controllers, odometry, TF, IMU, LiDAR and both cameras**. It publishes no velocity, lift or navigation goal commands. SLAM, docking, task management and navigation are separate. Controller command timeouts/braking while idle are expected.

Each launch creates `runtime/<session-id>/session.json`, generated URDF/controller files and logs. These are disposable runtime files. No old ROS timestamps or map registrations are supplied.

## Fixed world coordinates and headings

All values below use **Gazebo `world`, metres and radians**. They are not automatically `map` coordinates.

| Fixture | x | y | yaw |
|---|---:|---:|---:|
| Empty robot start | -3.40 | -1.00 | -pi/2 |
| Pre-docking navigation candidate | -3.40 | -3.00 | 0 |
| Pickup pallet model origin A | -1.45 | -3.00 | 0 |
| Pallet destination B | 3.00 | 3.00 | 0 |
| Parking reserve | 1.00 | 3.00 | pi |

The pickup and B coordinates retain the team's large-room definitions. **The robot start is deliberately different from the old `(-3,-3,0)` start:** it gives navigation a separate 2 m approach and keeps the candidate clear after conservative pooling with the floor pallet present. The candidate is geometrically qualified, not accepted by a joint docking trial. Configure the actual docking capture range and confirm the final camera view before using it in a full mission.

Initial robot spawn z is 0.005 m; initial pallet spawn z is 0.003 m. They settle normally under physics. The goal B describes the pallet model's planar origin, not a robot goal or an imposed payload height.

For every new scene/session, build a **fresh SLAM map** and verify `world/map` alignment. Old large-room PGM/YAML files and registration transforms do not describe these obstacle layouts. No fully known occupancy map is loaded into ROS by this bundle. The geometric previews and offline test grids are **oracles for fixture qualification**, not measured SLAM or accepted navigation.

## Dimensions, turning and task phases

- Unloaded planar model envelope, including forks and caster sweep: approximately **1.65 x 0.75 m**, x = -0.75..0.90 m relative to `base_footprint`.
- Fork root x = **0.35 m**, tip x = **0.90 m**; each tine is 0.55 x 0.08 m, with centres y = +/-0.18 m.
- Pallet: **0.60 x 0.80 x 0.14 m**, dynamic mass 3 kg, unchanged open fork pockets and marker 17.
- Unloaded rotation radius: physical 0.92650 m; navigation reference **1.03 m**, including the existing 0.10 m engineering allowance.
- Historical carried offset `(0.751442,-0.004045,-0.002721)` gives physical full-turn radius **1.12568 m**, requiring **1.23 m** with allowance/rounding. It is an unsynchronised historical reference, not a current payload measurement.

All-heading disk sweeps qualify the entire example route, including in-place final yaw adjustment. Offline previews additionally reserve **0.10 m beyond these planning radii**, and account separately for half the 0.05 m source-cell diagonal. Production-core compatibility checks use the existing 2,500-cell conservative pooling, its additional planning-cell allowance, and unchanged MDP/A* defaults.

The floor pallet is an obstacle during empty approach. It is removed from the floor only in the conditional loaded-route calculation, where it is part of the carried envelope. Parking checks add the placed pallet at B as an obstacle. All interior route obstacles are 1.2 or 1.4 m tall and intersect the existing LiDAR plane at approximately 0.975 m. The low pallet still needs its vision/mission geometry represented; it is below the LiDAR plane.

Compute the actual vehicle goal from this run's measured payload:

```text
T_world_base_goal = T_world_pallet_B * inverse(T_base_pallet)
T_map_base_goal   = T_map_world * T_world_base_goal
```

The historical offset illustrates base goal `(2.248549775,3.002000314,0.002721)` in world. **Do not send `(3,3,0)` as the vehicle goal or treat the illustration as a live transport plan.**

Arrival is stopped/released; it does not certify pallet placement. The user's current scope keeps automatic placement, lowering, reverse fork withdrawal and parking execution disabled. The one-metre withdrawal is a geometric reference: static obstacle clearance and the *post-withdrawal* parking route are checked, but 3D pocket contact, lowering and withdrawal have not been executed. A forward-only Follower must not simulate reverse withdrawal with a rearward goal.

## Marker contract for these new fixtures

| Marker | Dictionary / ID | Black-square length | Location |
|---|---|---:|---|
| Pickup | DICT_4X4_50 / 17 | 0.10 m | Existing pallet -X face; centre `(-0.302,0,0.07)` in pallet frame |
| B reference | DICT_4X4_50 / 23 | 0.30 m | Painted on east wall; centre world `(4.998,3,0.80)`, normal -X |

ID 23 is a **new acceptance-fixture definition**, included to support the proposal's B-marker requirement. It is not a claim that the existing team vision node already accepts it. Configure the appropriate camera and ID/size before integration; no teammate source was edited. The marker has no separate collider because it lies on the existing wall. Its quiet zone is 0.40 m wide.

For the conventional marker frame, x points world -Y, y world +Z, z world -X; its world quaternion `(x,y,z,w)` is `(0.5,-0.5,-0.5,0.5)`. The pallet B goal is **1.998 m west of the marker**, not at the marker centre. Full fixture transforms are in `acceptance_suite.json`. SDF patterns for both IDs decode correctly; actual docking-range detection and visual placement remain integration tests.

## Validation and evidence

Read `VALIDATION.md` and `validation/summary.json` for the final checks. Evidence is kept separate:

- `validation/geometry_report.json`: actual SDF colliders, conservative empty/loaded/parking routes, continuous swept disks and heading clearance.
- `validation/navigation_core_report.json`: **18 offline checks**, three legs x three worlds x MDP/A*, using the existing desktop Keran source unchanged. Source hashes are recorded.
- `validation/gazebo_smoke_summary.json`: actual Jazzy/Harmonic stationary spawn, controller activation, physics poses, LiDAR, odometry, joints and rendered images for all three final worlds. No motion commands are sent.
- `validation/marker_patterns.json`: six SDF visual patterns decoded with OpenCV, not actual camera-range acceptance.
- `validation/design_v1/` and `design_v2/`: rejected draft geometry/core results, retained explicitly as historical failures.

Recheck offline geometry and marker patterns:

```bash
python3 scripts/validate_geometry.py
python3 scripts/check_markers.py
python3 scripts/check_navigation_planners.py --mdp-package /path/to/mdp_keran
```

The geometry plotter needs NumPy/Matplotlib; the pattern decoder needs OpenCV ArUco. The current-package check needs the Keran source package, not ROS motion. To explicitly rerun real stationary simulator checks, with no other scene on domain 219:

```bash
python3 scripts/smoke_scenes.py --scene all --domain 219
```

`python3 scripts/generate_worlds.py` regenerates worlds and metadata from their fixed definitions; subsequent geometry/core/simulator checks and checksums must be refreshed after any geometry change. The vendored team files remain unchanged. `config/*_transport.json` records each fixture's complete static collision boxes for adapting the existing transport review; these files have `runtime_accepted=false` and require a fresh, selected session/map/current load before use.

## Project experiment protocol

The included `evaluation/trials_template.csv` has **120 empty result rows**: 20 paired seeds x 3 worlds x MDP/A*. It is a schedule, not completed evidence. Use the same seed, scene, robot, initial state, controller, safety dimensions, goal tolerances, sensor settings and exploration policy for each MDP/A* pair. Restart/reset the world and SLAM each trial; never initialize one planner with the other's completed map.

Record full transfer success, completion time, path length, collisions, minimum clearance, localisation error and pallet placement error. Save run-scoped failure reasons, including missed pickup, blocked route and timeout. Freeze pallet-level position/yaw criteria, full-mission time budget and retry policy **before** counting success. Base arrival at 5 cm / 0.10 rad alone is insufficient to count pallet placement. Report the static-world >=80% transfer target and other-world results separately; neither the map checks nor a numerical core pass establishes that target.

Use stochastic model trials for the separate MDP mathematics comparison. Gazebo's `--seed` fixes its random seed but does not make the real vehicle execute 0.8/0.1/0.1 grid transitions or guarantee bit-identical timing.

Only desktop `Map/` was created/changed for this task. The team repository, original maps, navigation source and GitHub branches were left as they were.
