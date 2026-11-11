# Live pre-docking geometry check — 11 November 2026

Operator: Ruijun, using the Ubuntu 26.04 ARM64 / ROS 2 Lyrical reference VM. This records the user's live terminal and Gazebo screenshots from this chat. ROS_DOMAIN_ID was 34. The early observations below are rounded display readings; a later complete operator-supplied measurement JSON is linked in the final section.

## Observations

| Observation | Gazebo world pose | map -> base_footprint |
|---|---|---|
| Initial stationary robot | X 0, Y 0, yaw 0 | X 0, Y 0, yaw 0 |
| After the first short straight movement | X 0.0497 m, Y about 0, yaw about 0 | X about 0.050 m, Y about 0, yaw about 0 |
| At the pre-docking test location | X 0.1484 m, Y about 0, yaw about 0 | X about 0.148 m, Y about 0, yaw about -0.200 degrees |
| Stationary pallet | X 1.5500 m, Y 0, Z about 0, yaw 0 | Pallet map pose not independently measured |

The last TF display includes simulation times around 615.8–616.61 seconds. Its RPY radians and degrees have different display rounding; do not treat the printed -0.003 rad as an exact unrounded measurement.

The short-movement observations support approximate local agreement of position and forward direction in this newly started SLAM session. They do not certify global localisation accuracy, alignment of previously saved maps, or an exact permanent world-to-map identity transform. The small map yaw correction must be respected when transforming a world-frame target.

## Fork-tip clearance

From the pinned model, the pallet entry face is world X = 1.55 - 0.30 = 1.25 m. At the observed zero-yaw base position, the fork tips are approximately X = 0.1484 + 0.90 = 1.0484 m. The nominal tip-to-entry gap is therefore **0.2016 m**.

A base pose near world (0.15, 0, 0 rad) is a geometric test candidate with approximately 0.20 m fork-tip clearance. It remains provisional. No production navigation goal was approved by this test.

## Camera 2 static detection

The separate window titled **Camera 2 - pre-docking probe** showed a green detected marker boundary and **id=17** while the robot was stationary at the above test location. The view included both forks and the pallet front.

**Result: a static Camera 2 detection was observed at approximately 0.20 m fork-tip clearance.** The screenshot does not establish continuous detection reliability, calibrated pose accuracy, a docking capture range or insertion success.

### Runtime compatibility fix and test isolation

The installed detector first exited while waiting for CameraInfo because it called `self.get_logger().warn(...)`; the Lyrical runtime reported that this method did not exist. A temporary copy at `/tmp/group17_aruco_probe.py` was used to continue the diagnostic:

- Replace `get_logger().warn(` with `get_logger().warning(`.
- Give the Camera 2 probe a distinct window title.
- Correct a hardcoded `camera1_optical_frame` label to `camera2_optical_frame` in this temporary Camera 2 diagnostic.
- Remap Camera 1 image/calibration subscriptions to Camera 2, override `marker_size:=0.1`, and use simulation time.
- Isolate TF, visibility and pickup outputs under `/predocking_probe/`.

The repository detector and installed original were not edited during this temporary probe. Its result must not be recorded as an unmodified pass of Imi's latest submitted module. The separately auto-launched Camera 1 window is not the Camera 2 evidence.

## Camera 2 pose sample

A later stationary sample was read from `/predocking_probe/tf` at simulation stamp 1449.332 seconds. It reported parent `camera2_optical_frame` and child `aruco_marker_17`:

| Optical translation | Reported value (m) | Model expectation at the recorded stationary pose (m) |
|---|---:|---:|
| X, image-right | -0.00172414 | approximately 0 |
| Y, image-down | +0.04655172 | approximately +0.046 |
| Z, camera-forward | +0.78794367 | approximately +0.7596 |

The expected forward distance assumes the recorded Gazebo poses stayed unchanged: marker X = 1.55 - 0.302 = 1.248 m, camera X = 0.1484 + 0.34 = 0.4884 m. Their difference is 0.7596 m.

This sample overestimates forward distance by approximately **0.02834 m (2.83 cm, 3.73%)** relative to that geometric expectation. It confirms that the temporary Camera 2 diagnostic publishes a marker pose. It does **not** establish acceptable docking accuracy or identify the cause of the discrepancy. Imi should collect multiple frames and measured distances, checking camera intrinsics, corner estimates and range stability before changing calibration or applying any correction.

Camera-to-marker range is different from fork-tip-to-entry clearance. With the recorded aligned geometry, `tip_gap = optical_Z - 0.558`; the sample would imply approximately 0.22994 m while the model gives 0.2016 m. The difference matters for insertion stopping conditions.

## Outstanding acceptance checks

1. Imi: investigate the single-sample range discrepancy above using multiple frames and measured distances before accepting pose accuracy.
2. Keran: test the actual route and stopping pose on the appropriate live/saved map with known-free coverage and the agreed footprint. Manual arrival is not a planner reachability test.
3. Imi: validate pose accuracy, alignment, stale/lost detection handling, the transition to bounded insertion, and independent pickup verification after lift. Complete-marker tracking cannot be assumed throughout deep insertion.
4. Perth: connect current-route arrival, docking activation, insertion completion and the real lift interface with exclusive velocity ownership.
5. Ruijun and the team: the later manual measurement supplies the stationary carried-pallet offset and footprint, as recorded below. Actual loaded navigation, placement and withdrawal remain to be verified.

No autonomous docking, insertion, pickup or A-to-B transfer is claimed by this live check.

## Point B scene definition and displayed zone

Transport destination `dropoff_B` is the desired pallet pose at world XY (0,-1.0), nominal resting Z 0 and yaw 0. The operator displayed the visual-only green zone in Gazebo; after correcting the spawn position through `/world/forklift_world/set_pose` to (0,-1,0.002), yaw 0, the service returned `data: true` and the screenshot showed the zone at the intended scene location. See [DROPOFF_B.md](DROPOFF_B.md) and [dropoff_B_definition.json](dropoff_B_definition.json).

The marker is a scene reference. The later carried-pallet measurement supplies calculated placement/map-snapshot references. The route, autonomous pickup, loaded transfer and placement remain outside this completed static scene/detection check.

## Later manual insertion and lifted-pallet measurement

The operator subsequently completed the characterisation sequence and pasted the full generated JSON at simulation TF stamp 7025.859 s. The vehicle was at world X=0.876087 and the pallet at world (1.55,0,0.080999), with zero displayed roll/pitch/yaw. Derived insertion depth is 0.526087 m. The pallet bottom was approximately 81 mm off the ground.

The measured pallet offset in `base_footprint` is (0.673913,0,0.080999), yaw 0. The corresponding loaded projection spans X [-0.75,0.973913], Y [-0.4,0.4] and requires a centred enclosing radius of 1.052856368 m before margins. The previous 1.03 m radius does not enclose this loaded projection. See [the measurement report](LOADED_GEOMETRY_2026-11-11.md), [supplied JSON](loaded_geometry_measurement_2026-11-11.json) and [recomputed checks](loaded_geometry_derived_checks_2026-11-11.json).

The supplied footprint and derived B references complete the current-fixture geometry handoff. The motion was controlled by a diagnostic with the existing lift interface, rather than the submitted vision/state-machine mission. No autonomous pickup, transport, lowering or withdrawal result follows from this measurement.

