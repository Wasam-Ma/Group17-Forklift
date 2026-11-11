# Live pre-docking geometry check — 11 November 2026

Operator: Ruijun, using the Ubuntu 26.04 ARM64 / ROS 2 Lyrical reference VM. This records the user's live terminal and Gazebo screenshots from this chat. ROS_DOMAIN_ID was 34. Values below are displayed, rounded observations rather than an exported ground-truth dataset.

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

## Outstanding acceptance checks

1. Read the probe's marker translation and compare forward optical distance with the model expectation, approximately **0.7596 m** at the observed position and zero pitch.
2. Keran: test the actual route and stopping pose on the appropriate live/saved map with known-free coverage and the agreed footprint. Manual arrival is not a planner reachability test.
3. Imi: validate pose accuracy, alignment, stale/lost detection handling, the transition to bounded insertion, and independent pickup verification after lift. Complete-marker tracking cannot be assumed throughout deep insertion.
4. Perth: connect current-route arrival, docking activation, insertion completion and the real lift interface with exclusive velocity ownership.
5. Ruijun and the team: confirm the carried-pallet footprint and define transport destination Point B, orientation and withdrawal clearance.

No autonomous docking, insertion, pickup or A-to-B transfer is claimed by this live check.
