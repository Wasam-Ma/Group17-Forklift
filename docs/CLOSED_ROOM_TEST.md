# Closed-room mapping fixture

This is an opt-in engineering test, not a completed autonomous mission. The
original two-wall scene remains the default (`closed_room:=false`). Use
`closed_room:=true` to generate four static walls, each 0.10 m thick and 2.20 m
high, centred on x/y = +/-3 m. The clear interior is 5.90 by 5.90 m. The original
front/side walls are extended to 6.10 m to overlap all corners; merely adding two
walls would leave gaps beside the original 5 m front wall.

The floor, low box, pallet pose, pallet collision geometry and marker, robot,
sensors and controllers are retained. The walls have matching visual and
collision geometry. No occupancy map, known-free cells, robot pose or navigation
goals are injected into ROS. Fresh SLAM still begins without a saved map. This
does not implement autonomous exploration or discover the pallet/B destination.

## Why use this fixture?

The open scene supplied returns from roughly half of the scan directions. On
13 November, the stationary scan had 173 finite hits out of 360 samples; the
rest have not been individually classified. After a short reverse movement the
map grew to 2,806 free and 77 occupied cells, but remained 77.77% unknown.
The closed fixture tests whether adding physical range-return surfaces improves
coverage. That hypothesis is not a confirmed diagnosis of every unknown cell.
Self-occlusion, scan density and SLAM integration still need live inspection.

Overall unknown fraction is not a navigation acceptance threshold. Check the
actual robot footprint and continuous task corridor; map bounds and unknown
regions must not be edited into free space. High-mounted 2D LiDAR cannot certify
low-box or pallet clearance. The 1.03 m review circle is a conservative geometric
review, not the literal vehicle outline or a localisation accuracy metric.

## Update and restart on the reference VM

Preserve the existing Desktop capture directories. Stop BOTH the simulator
launch and localisation launch with Ctrl+C and wait for them to exit. Starting a
new simulator resets simulation time, so the old localisation must not remain
running. Do not start duplicate launch processes.

In the existing mapping checkout:

```bash
cd "$HOME/Group17_Forklift_Mapping_Test" &&
GIT_SSH_COMMAND='ssh -i ~/.ssh/id_ed25519_github -o IdentitiesOnly=yes' \
git pull --ff-only origin sushma-localisation-slam &&
source /opt/ros/lyrical/setup.bash &&
colcon build --symlink-install --base-paths src \
  --packages-select group17_forklift group17_localisation
```

Terminal 1 (keep running; known VM software rendering settings):

```bash
source /opt/ros/lyrical/setup.bash &&
source "$HOME/Group17_Forklift_Mapping_Test/install/local_setup.bash" &&
export ROS_DOMAIN_ID=34 &&
LIBGL_ALWAYS_SOFTWARE=true QT_QPA_PLATFORM=xcb \
ros2 launch group17_forklift sim.launch.py \
  sensors:=true pallet_marker:=true closed_room:=true
```

Confirm the startup message names `closed_room` and Gazebo contains `front_wall`,
`side_wall`, `rear_wall` and `back_wall`. Start localisation ONCE in Terminal 2:

```bash
source /opt/ros/lyrical/setup.bash &&
source "$HOME/Group17_Forklift_Mapping_Test/install/local_setup.bash" &&
ROS_DOMAIN_ID=34 ros2 launch group17_localisation localisation.launch.py
```

After controller startup and fusion warmup, capture while stationary in a third
terminal. A fresh directory prevents mixing the old and new environments:

```bash
source /opt/ros/lyrical/setup.bash &&
source "$HOME/Group17_Forklift_Mapping_Test/install/local_setup.bash" &&
export ROS_DOMAIN_ID=34 &&
room_capture="$HOME/Desktop/Group17_ClosedRoom_$(date +%Y%m%d_%H%M%S)" &&
ros2 run group17_localisation mapping_handoff.py \
  --seconds 30 --output "$room_capture" &&
ros2 run group17_localisation mapping_audit.py \
  --snapshot "$room_capture/snapshot.json" \
  --profile "$HOME/Group17_Forklift_Mapping_Test/src/group17_localisation/config/mapping_fixture.json" \
  --output "$room_capture/coverage_review"
```

Open `coverage_review/coverage.svg` in Firefox. A single stationary viewpoint
may still give sparse coverage: the SLAM travel thresholds and repeated-ray
requirements remain unchanged. Review the scan, health/TF capture and map before
commanding bounded motion. A successful capture does not approve a route.

## Frame and experiment boundaries

Do not reuse the previous session's world/map transform or navigation goals.
Re-establish the correspondence from stationary observations in this session;
then Keran must validate pre-docking and loaded B routes against this map.
The provisional world fixture coordinates in `mapping_fixture.json` are only
engineering references. They are not discovery results.

The new room is a different environment revision. Do not combine its trial
statistics with the open scene as if identical. Future MDP and A* comparisons
must share the same frozen world, map/knowledge policy, starts, loads, goals and
controller settings. Four enclosing walls do not remove the existing low box;
this fixture is not the final obstacle-free MVP world or all three evaluation
worlds.

## Validation scope

Offline tests use only the Python standard library. They verify unchanged
default-world serialization, closed corners and matching wall collisions,
unchanged pallet/low-box geometry, boundary-ray intersections and launch argument
forwarding using explicit launch stubs. They do not execute ROS, native SDF
validation, OGRE, LiDAR rendering, physics, live mapping or autonomous transfer.

## Rotation-aware scan acceptance correction (13 November)

The earlier configuration set `check_min_dist_and_heading_precisely: false`.
SLAM Toolbox's scan-entry check in that mode gates on translation before the
mapper gets a chance to check heading. A stationary rotation therefore need not
add scans, even when the map topic continues publishing. In the reference test,
the grid hash remained unchanged after a pure rotation while the displayed map
pose followed the odometry heading. The revised configuration sets this option
to `true`, retaining the 0.05 m / 0.05 rad thresholds and all map occupancy rules.
A new scan can then pass this movement check when either threshold is reached;
subsequent mapper checks and scan matching still apply.

Source: [SLAM Toolbox shouldProcessScan](https://github.com/SteveMacenski/slam_toolbox/blob/ros2/src/slam_toolbox_common.cpp).
The source inspection explains the observed behaviour; installed-version live
acceptance remains required. Do not treat a fresh map header as changed grid data.

This option is loaded during configuration. Stop the localisation launch, update
and rebuild group17_localisation, then start localisation once while the existing
simulator remains running and the vehicle is stopped. Existing Desktop captures
are retained, but the running SLAM starts a new map/pose-graph session. After
READY, test a small rotation with BOTH velocities explicit (`--linear 0.0`).
Read the new Gazebo world pose, capture a stationary world/map pair and compare
map hashes/coverage. Re-establish world/map correspondence after restarting;
do not reuse a prior session's navigation goals.
