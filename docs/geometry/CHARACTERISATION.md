# Manual loaded-geometry characterisation

This diagnostic measures the model's carried-pallet offset and loaded footprint, then calculates **snapshot** vehicle reference poses for Point B. It does not accept or replace the vision controller, MDP navigation, task state machine or autonomous transfer test.

## Preconditions

Use the single running reference world `forklift_world`, ROS_DOMAIN_ID=34, with the robot and pallet still aligned near the tested pre-docking location and the corrected `dropoff_B_zone` present. Keep other drive-command publishers stopped. Gazebo, its controller stack and Sushma's SLAM should remain running.

Keep `geometry_report.json` next to `characterise_load.py`. No package rebuild or source checkout is required.

Each model-pose query has at most three attempts, with a 15-second timeout per attempt. An omitted model or failed query stops the sequence if retries fail; no initial SDF pose or cached position is substituted. The reference VM has independently listed `pallet` and read its world pose as `(1.55, 0, 0)` after an earlier lookup failed; the cause of that single failure is not yet established.

## Actions

- `poses`: read the forklift, pallet and B-zone model poses using the native Gazebo CLI.
- `insert`: perform a forward-only, slow straight test using odometry feedback. Default insertion depth is 0.53 m; speed is capped at 0.03 m/s. The test requires initial alignment, a controller subscriber, clock and odometry, rejects competing velocity publishers and stops on stale input, lack of progress or alignment error. It then checks the actual world poses, insertion depth and pallet shift before reporting success. This is manual geometry characterisation, not a visual docking acceptance test.
- `measure`: require the pallet to be off the ground in the centred carry fixture; record its pose relative to the vehicle, the projected loaded hull and enclosing-circle radius before margins, and the B pre-placement/placement/withdrawal poses in world and the current map snapshot. Lowering changes the vertical relationship; the placement calculation is planar.

Example sequence after sourcing Lyrical and the test workspace:

```bash
export ROS_DOMAIN_ID=34 &&
forklift_lift_script="$(ros2 pkg prefix group17_forklift)/lib/group17_forklift/lift.py" &&
python3 "$forklift_lift_script" 0.0 &&
python3 /tmp/group17_geometry/characterise_load.py poses &&
python3 /tmp/group17_geometry/characterise_load.py insert &&
python3 "$forklift_lift_script" 0.1 &&
python3 /tmp/group17_geometry/characterise_load.py measure
```

This example assumes the downloaded diagnostic and geometry report are in `/tmp/group17_geometry/`. Explicit `python3` invocation bypasses a CRLF shebang observed in the installed lift script. It does not edit that script or change its controller interface.

The measurement defaults to `~/Desktop/Group17_Loaded_Geometry.json`. If any command fails, the command chain stops; inspect its output before proceeding. The insertion test sends a final zero command when it owns velocity control. The script does not navigate to B, place the pallet, withdraw, or overwrite the submitted robot modules.

## Scope and validation

The script's syntax, pose-output parser and geometry calculations were checked locally, including a rotated/offset load and a nonidentity world-to-map transform. Bounded-query checks cover recovery from an omitted model, timeout and nonzero exit, plus permanent failure without a cached fallback. The operator then completed the sequence on the reference VM and supplied the resulting JSON. Its loaded hull and B-goal calculations were independently recomputed: see [the measurement report](LOADED_GEOMETRY_2026-11-11.md). This confirms that manual fixture run, not the production autonomous docking or transfer modules.

The map conversion is a timestamped snapshot from sequential stationary Gazebo-pose queries and the latest map TF, not a permanent calibration. Refresh it when SLAM corrects the map transform. A route, its known-free coverage, load retention during motion, placement and withdrawal need separate integration tests. Do not use the reported physical enclosing radius without agreed localisation/tracking and grid margins.

