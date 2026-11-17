# World/map registration and transport handoff — 18 November 2026

Later coverage and actual B arrival: [B_COVERAGE_READINESS_20261118.md](B_COVERAGE_READINESS_20261118.md). The 530-cell B rejection below belongs to the earlier map/session and is preserved as historical evidence. The later observed map clears that region.

Keran's local Gazebo test now provides **three stationary, exact-time world/map pose pairs** for a newly created 10×10 SLAM session. The local registration passed. This closes the registration-tooling task and supplies reproducible physics evidence. It does not register Sushma's old saved map, establish full-room localisation accuracy, or accept loaded transport.

## Actual result

| Item | Result |
|---|---|
| Team scene source | `integration/jazzy-harmonic@079af3b4ad44fea90a55fa36de27b8b0cd28a7b7` |
| Scene model | Matches the published large-room model at `958d089a78892469ddd271d4535f48496ecccbf7` |
| Local platform | ROS 2 Jazzy / Gazebo Harmonic; no Lyrical/Jetty acceptance claimed |
| New map session | `c1c412c77aa54bff85b2d260da612537` |
| ROS domain / GZ partition | `205` / `keran_waypoints_c1c412c77aa54bff85b2d260da612537` |
| Stationary position baseline | `0.574064 m` across three distinct positions |
| `T_map_world = (x,y,yaw)` | `(3.001310204, 3.005936023, 0.001261859)` |
| Maximum sample reprojection residual | `0.007580 m`, `0.001262 rad` |
| World/TF timestamp difference | `0 ns` for every stored pair |
| Map content digest | `0d2001b94157a8ba41870e8523a113e168c9f0d071ee171d8ccfc1241ea9b6f6` |
| Teardown | Stationary stop confirmed, then simulator/SLAM closed; zero remaining domain nodes or velocity publishers |

Use `T_map_base = T_map_world × T_world_base`. World scene definitions remain in `world`; navigation goals remain in `map`. The Gazebo forklift model origin and URDF `base_footprint` share the planar reference in this pinned model. `base_link` has a vertical 0.20 m fixed offset, with zero planar translation/yaw. Recheck this assumption for a changed model.

Residuals measure consistency at these local positions. All samples are near pickup; they do not demonstrate absolute accuracy at B. The session was closed after collection. Its capture is archived evidence, not a ready-to-run plan for a restarted simulator. Recollect registration in the intended live session, or separately validate localisation against a saved map; loading a PGM does not resume the original SLAM session.

## What actually moved

The empty forklift spawned at world `(-3,-3,0)`; the observed pickup pallet remained near `(-1.45,-3,0)`. No docking, insertion, lifting, loaded transport or parking action ran.

The first run applied the strict current-map envelope check. Unknown cells near the stationary body rejected the reverse corridor, and **no nonzero velocity was sent**. This rejected run is retained as `run1/`.

The second run explicitly selected simulator-scene-assisted mapping. The generated complete Gazebo collision scene and observed pallet pose were checked before each bounded action; known occupied/uncertain map cells and map boundaries also remained blockers. A 1.08 m disk exceeded the unloaded 1.03 m navigation profile. Actions were a +0.35 rad scan sweep and return, followed by two approximately 0.30 m reverse calibration strokes, at at most 0.15 rad/s and 0.05 m/s. Fresh world/odometry watchdogs, exclusive command ownership and stopped feedback applied. Unknown cells were preserved; subsequent coverage came from real simulated laser observations.

This is assisted calibration/mapping, not accepted autonomous exploration or MDP navigation. The production Planner still blocks unknown cells. The sampler itself is read-only and has no velocity, goal, lift or task-state publisher. The separate simulator harness owns only diagnostic motion.

## New reusable code

- `src/mdp_keran/mdp_keran/registration.py`: stationary history, replay/reset rejection, spatial separation, three-position baseline and map-digest binding.
- `src/mdp_keran/mdp_keran/registration_node.py`: Gazebo observations and TF lookup **at the actual Gazebo header timestamp**. No latest-TF substitution, invented timestamps or fabricated second location.
- `ros2 run mdp_keran record_registration`: read-only collector for the intended live Jazzy/Harmonic session.
- `scripts/validate_world_map_registration.py`: isolated simulator reproduction using the pinned team scene and existing bounded diagnostic helpers.
- `scripts/review_registered_large_room.py`: conditional B/parking review, retaining the historical-load limitation.

The collector requires sustained stopped world pose and fresh stationary odometry, three positions separated by at least 0.25 m, a total baseline at least 0.50 m, and a final map capture within 5 s. The existing runtime consumer independently recomputes the transform and checks session, map digest and pose consistency. Historical two-position consumers retain their existing checks; thresholds were not weakened.

## Using the read-only collector with Imi

Keep the actual simulator/SLAM session alive. Source the updated navigation package and use the same ROS domain **and** `GZ_PARTITION` as the simulator. This recorder currently requires Harmonic's `gz.transport13` / `gz.msgs10` Python bindings.

```bash
ros2 run mdp_keran record_registration \
  --session-id UNIQUE_LIVE_MAP_SESSION \
  --output /tmp/current_registration --timeout 300
```

The collector does not move the vehicle. The authorised owner supplies three independently checked empty-fork positions and stops at each. Remain stopped at the final position until capture succeeds. Never change SLAM/Gazebo sessions while collecting. Outputs are `capture.json`, `registration.json` and the complete atomic `registration_bundle.json`. Use that matched pair for [transport preparation](TRANSPORT_B_HANDOFF_20261118.md).

For simulator reproduction, first build/source the two unmodified team packages from the pinned integration commit, then build/source `mdp_keran`. Do not run the task manager, docking, another follower or a second velocity owner with this harness. In an otherwise unused environment:

```bash
export ROS_DOMAIN_ID=205
python3 scripts/validate_world_map_registration.py \
  --allow-scene-assisted-mapping --output /tmp/new_registration_run
```

The harness uses a unique GZ partition and closes its children. Without the assistance flag it retains strict map checking and can reject an initially unmapped corridor. Keep logs/temp/cache writable, as in `scripts/local_env.sh`; source the new large-room team overlay last so an older scene cannot take precedence.

## Teammate's supplied load geometry

The teammate record gives pallet-model centre relative to forklift model:

`(0.751442, -0.004045, -0.002721)` metres/metres/radians.

It reports 79.855 cm advance, 10.15 cm fork-root clearance and 44.85 cm tip insertion, using root x=0.35 m, tip x=0.90 m and pallet length 0.60 m. The queries have no timestamps. It remains an approximate historical stopped-load reference, conditional on both objects remaining stationary during the queries. It is not a synchronized current-session payload observation or retention proof.

For pallet destination world `(3,3,0)`, this reference yields:

- **Vehicle placement world** `(2.248549775, 3.002000314, 0.002721)`.
- **Vehicle placement map in the archived session only** `(5.246070090, 6.010771299, 0.003982859)`.
- **Required loaded navigation radius** `1.23 m`, including the existing provisional 0.10 m engineering allowance. A fixed 1.16 m floor is insufficient for this offset. The transport code recalculates and enforces the larger radius from its supplied payload input.

No historical load was relabelled `measured_current_session`, and no runtime transport input file was generated from it.

## What remains before transport

This new map has **10.825% unknown cells**. With the 1.23 m reference load envelope, B overlaps **530 unknown source cells**, and the loaded route returns `invalid_goal`. The known physical scene has space at B, but current SLAM coverage does not support it. The offline unloaded route back to world `(-3,-3,0)` passes; no navigation arrival test ran in this session. Parking remains world `(1,3,π)` with a blocked map route and execution disabled.

Next, in the intended team live session:

1. Extend observed map coverage around B and the loaded corridor; retain unknown cells until actually observed.
2. Collect current-session registration and a **simultaneous, timestamped forklift/pallet pose after lift**, or another agreed current payload measurement. Compute `T_base_pallet = inverse(T_world_base) × T_world_pallet`.
3. Rebuild the bound transport plan, check its loaded route/final heading, confirm actual cargo for that pickup run, then exercise `/task/transport_request` → navigation → stopped/released at B.

After arrival, Imi/the placement owner handles lowering and complete fork withdrawal. Parking is still preparation only. The pickup producer's raised-lift monitoring lifecycle must be ended or extended by its owner before later lowering; Keran's code does not edit teammate lifecycle logic.

Evidence: `evidence/world_map_registration_20261118/`, especially `run2/registration_bundle.json`, `run2/result.json`, `review/registered_scene_review.json` and `cleanup.json`. Earlier saved-map and numerical transport-interface evidence remains under `evidence/large_room_transport_20261118/` and describes its stated inputs only.

## Verification

The final source suite passed **261 tests**; the installed navigation-package suite passed **232 tests**. All **41 installed runtime/configuration/launch/package files** match source hashes. The installed `record_registration --help` entry point works. Negative tests cover mismatched timestamps, moving/stale feedback, invented world poses, replay/reset, insufficient positions and map-time/digest mismatches. Actual Gazebo evidence validates the positive capture path. The earlier numerical ROS transport test validates arrival/release interfaces, not loaded Gazebo physics. No teammate source was changed.
