# Mapping delivery and acceptance — Group 17

This update prepares Sushma's mapping handoff for the reference Ubuntu 26.04
ARM64 / ROS 2 Lyrical / Gazebo Jetty environment. It adds read-only capture and
coverage tools. **No new live map, accepted navigation goal or autonomous run
was created on the Mac.**

## What is delivered

- `mapping_handoff.py`: observes the live map, scan, wheel odometry, IMU, local
  fusion guard and TF; saves the original occupancy values in `snapshot.json`,
  a conservative PGM/YAML export, publisher information and a timed pose trace.
- `mapping_audit.py`: checks known-free coverage at the current pose and,
  only when an explicit world/map correspondence is supplied, the provisional
  pre-docking and Point B review poses. Outputs `coverage.json` and `coverage.svg`.
- `mapping.launch.py`: starts SLAM only when the local EKF is already running.
  The existing `localisation.launch.py` still starts both SLAM and EKF.
- `mapping_fixture.json`: references the measured geometry supplied by Ruijun.
  World coordinates are **engineering test-fixture knowledge**, not knowledge
  available to an autonomous robot at mission start.
- SLAM minimum range is set to 0.08 m, matching the pinned shared robot config.
  Check the actual `/scan.range_min` if the simulator uses a different revision.

## Existing-map result and honest limits

The existing `maps/improved_test_map.pgm` is unchanged: 118 x 109 cells at
0.05 m/cell, with 3,008 free, 37 occupied and **9,817 unknown cells (76.33%)**.
The exact source and Git blob hash are in the saved-map evidence JSON.

There is no implicit `world == map` assumption. The main evidence has no
transformed goals. A **separately labelled hypothetical identity-frame review**
shows missing coverage around all four fixture review poses. This is a request
to gather more sensor observations, not permission to paint unknown space free.

The checker uses a 1.03 m unloaded review radius. For the measured carried pallet
it uses the 1.052856 m enclosing radius plus a provisional 0.10 m review margin.
Keran's current planner still has a 1.03 m default radius: that setting must not
be silently reused for the loaded mission. A footprint-aware planner may be less
conservative, but requires its own continuous collision and tracking validation.

Even a green coverage disk is not a route, turning-sweep or collision guarantee.
The high-mounted 2D LiDAR can miss low obstacles and the pallet. Keep those checks
explicit. This helper never changes the planner, publishes a goal, drives the
robot, publishes TF or fabricates observed map cells.

## Build an isolated reference workspace

Keep the already-tested baseline intact. In a fresh Ubuntu terminal:

```bash
export GIT_SSH_COMMAND='ssh -i ~/.ssh/id_ed25519_github -o IdentitiesOnly=yes'
git clone --branch sushma-localisation-slam --single-branch \
  git@github.com:Wasam-Ma/Group17-Forklift.git \
  "$HOME/Group17_Forklift_Mapping_Test" &&
cd "$HOME/Group17_Forklift_Mapping_Test" &&
source /opt/ros/lyrical/setup.bash &&
rosdep install --from-paths src --ignore-src -r -y --rosdistro lyrical &&
colcon build --symlink-install --base-paths src
```

If that directory exists, inspect it before updating; do not delete another
test workspace. This branch provides the baseline simulator plus localisation.
It does not include Keran's MDP, Perth's manager or Imi's branch automatically.

For **each** following terminal:

```bash
source /opt/ros/lyrical/setup.bash &&
source "$HOME/Group17_Forklift_Mapping_Test/install/local_setup.bash" &&
export ROS_DOMAIN_ID=34
```

Use one simulator in that domain and retain the graphics settings that already
work on the reference VM. Close older simulation processes before starting it.

Terminal 1:

```bash
ros2 launch group17_forklift sim.launch.py sensors:=true pallet_marker:=true
```

Terminal 2:

```bash
ros2 launch group17_localisation localisation.launch.py
```

Do not also start `ekf.launch.py` or `mapping.launch.py`: the combined launch
already includes them. When testing alongside an already-running EKF instead,
start **only** `mapping.launch.py` to add SLAM.

## First capture: stationary inputs and frames

Wait until `/map` is publishing and `/localisation/fusion_status` is READY.
Keep other driving/docking/mission nodes stopped. In Terminal 3:

```bash
mapping_run="$HOME/Desktop/Group17_Mapping_$(date +%Y%m%d_%H%M%S)"
ros2 run group17_localisation mapping_handoff.py \
  --seconds 20 --output "$mapping_run"
```

The program returns 0 when its input observation checks pass, or 2 when an
observation needs attention. It saves diagnostics even when checks fail. It
refuses an existing output directory so earlier evidence is not overwritten.

Expected TF ownership:

| Transform | Expected role |
| --- | --- |
| map -> odom | SLAM Toolbox |
| odom -> base_footprint | differential-drive controller, one publisher |
| chassis / forks / sensors | Robot State Publisher |
| docking_odom | private local EKF integration origin; no published TF |

The recorder associates observed dynamic TF messages with publisher GIDs and
node names and rejects multiple observed authorities for the two global edges.
Inspect the listed node names as well: a short capture cannot prove that a
second publisher will never appear later. Startup TF errors are reported
separately from the recent-chain check.

The original grid values, resolution, origin and yaw are preserved in the JSON.
The PGM/YAML export is intentionally trinary: values 0..19 are free, 65..100
occupied, and all others remain unknown. No interpolation or size reduction is
performed. Keran can conservatively pool the map inside his planner; there is
no requirement for Sushma to force the source map below 2,500 cells.

## Mapping and motion observation

Use the already-tested manual controls as the only velocity source and observe
the actual Gazebo scene. Map from multiple translated positions around the
approach and B region, including space for the complete loaded vehicle to turn
and withdraw. A 360-degree sensor rotation at one location does not reveal all
occluded space. Do not drive toward an unknown corridor based only on this
read-only report, especially near low obstacles.

Run this recorder alongside the authorised manual driver:

```bash
mapping_motion="$HOME/Desktop/Group17_Mapping_Motion_$(date +%Y%m%d_%H%M%S)"
ros2 run group17_localisation mapping_handoff.py \
  --seconds 45 --require-motion --output "$mapping_motion"
```

The motion check requires at least 0.10 m translation or 0.15 rad yaw change in
the observed odometry TF trace. It checks changing feedback, **not** localisation
accuracy or actual chassis motion; confirm chassis motion in Gazebo. No new
ground-truth accuracy claim can be made from this trace alone.

To examine SLAM independently while the local fusion issue is being diagnosed,
use `--mapping-only` explicitly. That capture is labelled and cannot count as
acceptance of the new fused docking feedback.

## World/map pairing and candidate review

First stop the robot. Read its **current** Gazebo `forklift` model X, Y and yaw,
checking that the model origin is the base_footprint convention. Do not reuse
the 11 November numbers or assume identity. Add those three numbers to a fresh
stationary capture using `--world-base X Y YAW`.

Example command structure; replace the three uppercase values before running:

```bash
ros2 run group17_localisation mapping_handoff.py \
  --seconds 20 --output "$HOME/Desktop/Group17_Mapping_Pair1" \
  --world-base CURRENT_WORLD_X CURRENT_WORLD_Y CURRENT_WORLD_YAW
```

The recorder requires a stationary odometry window, derives
`T_map_world = T_map_base * inverse(T_world_base)` and labels the result
**provisional**. Validate with another translated/rotated stationary observation
from the same simulation before agreeing coordinates with Keran. A single pair
does not establish accuracy; SLAM corrections can change the correspondence.
Refresh the pairing when using a new map revision. No static world/map TF is
automatically published.

Audit that capture (with your actual output directory):

```bash
mapping_share="$(ros2 pkg prefix group17_localisation)/share/group17_localisation"
ros2 run group17_localisation mapping_audit.py \
  --snapshot "$HOME/Desktop/Group17_Mapping_Pair1/snapshot.json" \
  --profile "$mapping_share/config/mapping_fixture.json" \
  --output "$HOME/Desktop/Group17_Mapping_Pair1_Review"
```

Open `coverage.svg`. Red disks and the JSON cell counts identify where unknown,
uncertain, occupied or out-of-map cells intersect the supplied review envelope.
**Occupied cells require obstacle/route review, not erasure.** If the capture
has no world/map pair, only the current map-frame base pose is audited. The
candidate labelled `predocking_020m_gap` is distinct from transport destination
Point B and remains unapproved.

Saved-map-only inspection is also available with `--map-yaml /path/to/map.yaml`
instead of `--snapshot`. An explicit `--map-from-world X Y YAW` is an unverified
engineering hypothesis and stays labelled as such in the report.

Do not use the old hardcoded `pallet_annotations.py` positions to infer frame
alignment. They are historical provisional annotations, not calibrated goals.

## Deliver to Keran and the integration lead

Upload the capture directory to a new evidence folder in the branch, containing:

1. `map.pgm` + `map.yaml`, lossless `snapshot.json` and `session.json`.
2. `coverage.json` + `coverage.svg` from the corresponding map revision.
3. Commit, exact commands, VM versions, current start pose and TF publishers.
4. Proposed pre-docking and B coordinates with frame/yaw and provisional status.
5. Real camera-view evidence and a named list of failed or untested checks.

Sushma supplies coverage and frame evidence; Keran validates a continuous path
with the current loaded/unloaded geometry and controller tolerances. Ruijun and
Imi validate fork clearance, live marker visibility and capture. Perth wires the
accepted handover and feedback. The saved JSON deliberately leaves the selected
navigation goal null: no teammate's approval is inferred from map publication.

## Offline checks and remaining acceptance

```bash
python3 -m unittest discover -s src/group17_localisation/test -v
```

The new checks cover rotations, cell-square intersections, unknown/boundary
handling, image row orientation, missing/stale inputs, duplicate TF sources and
provisional coordinate pairing. ROS wrapper tests use explicit stubs. Actual
colcon installation, DDS QoS, mapping/TF publication and VM runtime must still
be tested using the steps above. Broader quantitative localisation evaluation
remains a separate project deliverable.

API/format references: [rclpy Node](https://github.com/ros2/rclpy/blob/rolling/rclpy/rclpy/node.py),
[TF buffer](https://github.com/ros2/geometry2/blob/rolling/tf2_ros_py/tf2_ros/buffer.py),
[OccupancyGrid layout](https://github.com/ros2/common_interfaces/blob/rolling/nav_msgs/msg/OccupancyGrid.msg),
[Nav2 map I/O](https://github.com/ros-navigation/navigation2/blob/main/nav2_map_server/src/map_io.cpp).
