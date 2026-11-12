# Vision and docking repair — 12 November 2026

This change updates `feature/Imi-Detection` directly. It does not change the robot
geometry, merge the other module branches, or demonstrate an autonomous pickup.
The local numeric and regression tests pass; live ROS 2 Lyrical / Gazebo Jetty
acceptance is still required.

## What changed

- Correct Linux interpreter lines and LF endings for the vision executables.
  Replace the removed logger call and remove the SciPy dependency.
- Default to Camera 2, marker ID 17, `DICT_4X4_50`, and a **0.10 m black square**.
  Camera information must match the image dimensions and optical frame.
- Validate image age, calibration, PnP results and reprojection error. Publish
  camera, base and fork poses using TF at the image timestamp. A steady-clock
  watchdog reports stale data even if simulation time stops.
- Separate detection from pickup verification: seeing the marker can never
  publish `/task/pickup_ok` from the detector.
- Replace visibility-only forward motion with an explicitly enabled, bounded
  alignment/insertion prototype. Default behaviour is to publish no velocity.
- Add installation rules, dependencies, an optional vision launch, and offline
  regression tests.

## Important remaining limitation

**The current Camera 2 view may lose the complete marker after deep insertion.**
The pickup verifier therefore may remain false even when the physical pickup
succeeds. It needs a visible pre-lift baseline and fresh post-lift marker poses
to show that the pallet rose and stayed with the forks. Joint motion or marker
visibility alone is insufficient evidence. If that evidence is unavailable,
the task manager must time out or report an unverified pickup.

This is a sensing/integration issue still to resolve with Imi: validate a camera
or marker arrangement that can observe the load throughout the verification
window, or implement another separately validated load sensor. This change does
not silently turn a joint-height check into a successful pickup.

The insertion prototype permits expected close-range marker loss **only after**
five distinct aligned images, during an odometry-bounded insertion phase. It is
not continuous visual servoing during that phase, and wheel odometry cannot
prove actual insertion if the wheels slip or the forks hit the pallet.

## Reference geometry and limits

The code targets the current Group 17 fixture: ROS +X forward, +Y left, +Z up;
Camera 2 at base X = 0.34 m; fork tips at base X = 0.90 m; marker centre 0.002 m
in front of the pallet entry plane. These are model-specific assumptions.
Recheck them if the model or marker placement changes.

The alignment stand-off is a nominal **0.20 m fork-tip gap**. The insertion
distance is measured stand-off plus **0.50 m nominal penetration**, rather than
camera-to-marker distance alone. `range_uncertainty` defaults to 0.04 m and the
configuration rejects penetration plus that allowance above 0.54 m. This is an
engineering test allowance, not a calibrated error guarantee or a physical
collision certificate. One earlier static sample overestimated range by about
0.028 m; no unvalidated bias subtraction is applied.

Nominal capture limits include lateral line error <= 0.15 m and yaw <= 0.35 rad;
only much smaller offsets have been exercised in the offline kinematic tests.
The controller can reverse approximately 0.25 m to obtain correction space.
**Validate the whole swept area, including the rear of the vehicle, before
activation.** This local prototype has no obstacle-avoidance or collision sensor.
Its 0.35 m alignment bound is displacement from the starting pose, not total
path length. Default speed limits are 0.03 m/s and 0.15 rad/s; all timeouts are
wall time, so a very slow VM can time out.

## Interfaces

| Interface | Type | Meaning |
| --- | --- | --- |
| `/camera2/image_raw`, `/camera2/camera_info` | `sensor_msgs/Image`, `CameraInfo` | Detector inputs; sensor-data QoS |
| `/aruco/marker_pose` | `geometry_msgs/PoseStamped` | Marker pose in the image optical frame |
| `/aruco/marker_pose_base` | `geometry_msgs/PoseStamped` | Same observation in `base_footprint` |
| `/aruco/marker_pose_fork` | `geometry_msgs/PoseStamped` | Same observation in `fork_carriage_link` |
| `/aruco/entry_pose` | `geometry_msgs/PoseStamped` | Pallet entry XY and approach yaw in `base_footprint`; Z is marker height |
| `/aruco/visible` | `std_msgs/Bool` | Current valid, fresh detection; not pickup success |
| `/aruco/status` | `std_msgs/String` | Detector validity or waiting reason |
| `/aruco/image` | `sensor_msgs/Image` | Annotated image; sensor-data QoS |
| `/docking/set_enabled` | `std_srvs/SetBool` | Explicitly activate or disable local motion |
| `/mdp/follower/set_control` | `std_srvs/SetBool` | Navigation must acknowledge `false` before docking takes control |
| `/drive_controller/cmd_vel` | `geometry_msgs/TwistStamped` | Exclusive velocity output while docking owns control |
| `/task/docking_done` | `std_msgs/Bool` | Alignment completed in the current docking run |
| `/task/insertion_ok` | `std_msgs/Bool` | Bounded odometry insertion completed; not proof of contact/load support |
| `/docking/status` | `std_msgs/String` | JSON: run ID, state, reason and completion flags |
| `/task/state` | `std_msgs/String` | Task-manager stage, including `LIFT` then `VERIFY_PICKUP` |
| `/task/pickup_ok` | `std_msgs/Bool` | Fresh visual evidence of pallet rise with fork-relative stability |
| `/pickup/status` | `std_msgs/String` | Verification result or missing evidence |

`/drive_controller/odom` must use `odom` -> `base_footprint`. Fresh
`/joint_states`, `/clock`, and the robot's sensor/fork TF tree are also required.
All measurement poses retain the image timestamp. TF publishes
`camera2_optical_frame` -> `aruco_marker_17` when using the default camera.

## Build and first stationary check on Ubuntu

Use an isolated checkout so the existing tested baseline is preserved. These
commands target the **complete GitHub branch**, not the partial local repair
directory. Use the existing account-level GitHub SSH key.

```bash
GIT_SSH_COMMAND='ssh -i ~/.ssh/id_ed25519_github -o IdentitiesOnly=yes' \
  git clone --branch feature/Imi-Detection --single-branch \
  git@github.com:Wasam-Ma/Group17-Forklift.git \
  "$HOME/Group17_Forklift_Vision_Fix"

cd "$HOME/Group17_Forklift_Vision_Fix" &&
source /opt/ros/lyrical/setup.bash &&
rosdep install --from-paths src --ignore-src -r -y --rosdistro lyrical &&
python3 -m unittest discover -s src/group17_forklift/test -v &&
colcon build --symlink-install --base-paths src
```

If the chosen checkout directory already exists, inspect its changes before
updating it; do not overwrite it with a second clone. `rosdep` requires the
standard ROS dependency setup and may request package-install permissions.
Check that `python3 -c 'import cv2; print(cv2.__version__, hasattr(cv2, "aruco"))'`
reports ArUco support and that `cv_bridge` imports in the sourced ROS environment.

Close any previous simulation in this test domain before starting another.
Apply the already tested VM rendering settings when launching Gazebo.

Terminal 1:

```bash
source /opt/ros/lyrical/setup.bash &&
source "$HOME/Group17_Forklift_Vision_Fix/install/local_setup.bash" &&
export ROS_DOMAIN_ID=34 &&
ros2 launch group17_forklift sim.launch.py \
  sensors:=true pallet_marker:=true aruco:=false
```

Terminal 2, stationary vision check:

```bash
source /opt/ros/lyrical/setup.bash &&
source "$HOME/Group17_Forklift_Vision_Fix/install/local_setup.bash" &&
export ROS_DOMAIN_ID=34 &&
ros2 launch group17_forklift vision.launch.py \
  show_debug:=true require_navigation_release:=false
```

`aruco:=false` prevents the simulation launch from starting a duplicate detector.
`require_navigation_release:=false` is **only for an isolated test with no MDP or
other velocity publisher**. Docking still starts disabled, so this command alone
must not drive the robot. For integration, use the default `true` and run Keran's
release service. That package is on the MDP branch and is not included here.

Terminal 3, inspect the result:

```bash
source /opt/ros/lyrical/setup.bash &&
source "$HOME/Group17_Forklift_Vision_Fix/install/local_setup.bash" &&
export ROS_DOMAIN_ID=34 &&
ros2 topic echo /aruco/entry_pose geometry_msgs/msg/PoseStamped \
  --once --no-daemon
```

Compare range, lateral sign and heading against the known fixture before motion.
Also confirm `/aruco/status` becomes `valid`, `/aruco/visible` becomes false when
the stream or marker disappears, and `/task/pickup_ok` remains false with the
pallet on the ground. The Camera 1 mast view is not a substitute for Camera 2.

## Controlled motion and task-manager integration

Once the stationary pose and clear corridor are checked, forks are lowered, and
all other velocity sources have released control:

```bash
ros2 service call /docking/set_enabled std_srvs/srv/SetBool '{data: true}'
```

With the default navigation-release requirement, this acknowledges an activation
request, not completed activation. The node waits for Keran's release-service
reply plus 0.25 seconds; inspect `/docking/status` for `ALIGN`, `INSERT`, `DONE`
or `FAILED`. It does not interpret an old retained `docking_ready` message as a
new mission. Perth must associate the handover with the current navigation goal
and call this service deliberately. No global velocity multiplexer is added.

Disable explicitly to stop/release and clear completion flags before each retry:

```bash
ros2 service call /docking/set_enabled std_srvs/srv/SetBool '{data: false}'
```

A failed run continues sending zero while it owns control until disabled. At
successful insertion, it sends one final zero and then stops publishing velocity.
The task manager must reconnect navigation control for a later transport phase;
this patch does not implement that full-cycle coordinator.

Pickup verification requires the task manager to publish `LIFT` before starting
the real lift trajectory, then `VERIFY_PICKUP`. A low-fork, stationary, visible
baseline must have been recorded during `LIFT`. During verification, three
distinct fresh observations must show at least 0.04 m marker rise, agreement with
fork travel within 0.02 m, and fork-relative position stability within 0.025 m;
fork travel must be at least 0.05 m. These are initial fixture thresholds, not
statistical accuracy claims. Missing evidence returns false and a status reason.
Do not manually publish success flags to claim an autonomous test passed.

## Acceptance still to run

1. Build and start all three nodes on Ubuntu 26.04 ARM64 / Lyrical / Jetty.
2. Measure Camera 2 poses at several distances and small yaw/lateral offsets;
   check the marker normal and base/fork transforms against the model.
3. Confirm loss/stale stream, paused clock, stale odometry, failed navigation
   release and explicit cancellation all stop or prevent motion.
4. Run low-speed alignment/insertion against the actual pallet collision model;
   check pocket clearance, contact, wheel slip and the caster visually and in logs.
5. Exercise empty-fork and real loaded-lift verification, resolving the visibility
   limitation before declaring pickup verification complete.
6. Integrate the task-manager handover, transport, Point B placement and withdrawal
   on their respective branches. None is demonstrated by the offline tests here.

Save the exact commit, commands, ROS/Gazebo versions, logs and video with results.
Offline evidence is in `docs/evidence/vision_repair_offline_2026-11-12.txt`.
