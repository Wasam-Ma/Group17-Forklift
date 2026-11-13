# Wheel + IMU feedback for local visual docking

This integration connects Sushma's local EKF to Imi's alignment/insertion and
stationary pickup checks. It preserves the existing SLAM/navigation TF chain.
No camera angle, robot geometry, marker, map, planner or task-manager code is
changed by this update.

## Data contract

```text
/drive_controller/odom ---- validation/covariance ---- /localisation/odom ---+
                                                                         |
/imu -------------------- validation/covariance ---- /localisation/imu ----+--> EKF
                                                                               |
                                                        /localisation/ekf_prediction
                                                                               |
                                       wheel + IMU + prediction freshness gate
                                                                               |
                                       /localisation/odometry/filtered ----------+--> Imi
                                       /localisation/fusion_status -------------+--> Imi
```

- Guarded feedback: `nav_msgs/msg/Odometry` on
  `/localisation/odometry/filtered`.
- Parent frame: **`docking_odom`**, child frame: **`base_footprint`**.
- Status: `std_msgs/msg/String` containing JSON with `state`, `ready`, `reason`,
  `frame_id`, and integer `stamp_ns` (ROS time nanoseconds).
- Configured filter frequency: 30 Hz. Steady-clock guard/status checks: 20 Hz.
  Measure actual received rates in the reference VM; configuration is not a
  measured rate or latency guarantee.
- Both sensor inputs and the prediction must remain valid and fresh for at least
  0.5 seconds before the gate reaches `READY`.
- Default source timeout: 0.35 seconds, checked against arrival wall time and
  ROS measurement timestamps. Duplicate and old stamps cannot refresh a source.
- Once ready, a source fault or timeout latches `FAULT`. Restoring a stream does
  not silently resume the mission; restart localisation and reset/restart the
  docking nodes while the vehicle is stopped.
- Valid sensor forwarding is independent of the consumer lockout. Even after
  `FAULT`, fresh, increasing, validated wheel/IMU packets keep feeding the EKF.
  This cannot re-enable the guarded estimate. Stale, future, duplicate or
  malformed input is rejected in either state.
- `first_fault` in the status JSON freezes timing at the first fault: source,
  reason, configured timeout, last observed clocks, and each source's wall age
  and ROS message age with timeout flags. Later recovery cannot overwrite it.

The public feedback is gated; `/localisation/ekf_prediction` is **not** a healthy
sensor heartbeat and must not be fed directly into docking. An EKF may continue
predicting after IMU input stops. Imi checks both the guarded estimate and the
status heartbeat; a non-ready status fails active docking instead of waiting for
the estimate alone to age out. These are scheduled software watchdogs, not a
hard real-time or zero-latency stop guarantee. Measure stop latency in Gazebo.

## Why a private coordinate frame?

This EKF fuses wheel forward velocity and IMU yaw rate, not an externally supplied
absolute pose. Its integration origin is arbitrary, especially if it starts after
the forklift has already moved. Labelling that new origin as the existing global
`odom` origin would be misleading.

The local controller uses change in position and yaw since insertion starts;
a fixed translation/rotation of that integration origin cancels. ALIGN continues
using the marker pose relative to the robot. Pickup uses the filtered body twist
to check that the vehicle is stationary, and retains the original `odom` TF for
visual marker height.

No `docking_odom` TF is published. Do not use this private pose directly as a
`map` navigation goal or substitute it into the SLAM TF chain.

The existing TF publishers remain:

- `map -> odom`: SLAM Toolbox.
- `odom -> base_footprint`: differential-drive controller, once only.
- Robot sensor and fork transforms: Robot State Publisher.
- The local EKF has **`publish_tf: false`**.

## Covariance and measurement policy

The adapter preserves existing valid positive sensor variance. Only an entirely
zero covariance matrix receives the existing provisional variance for the fused
component: wheel forward velocity `0.0025 (m/s)^2`, IMU yaw rate
`0.0004 (rad/s)^2`. These assumptions are not calibrated sensor accuracy.
Nonfinite, nonsymmetric or non-positive-semidefinite source covariances are
rejected. An IMU angular-velocity covariance beginning with `-1` means that
measurement is unavailable and cannot count as a healthy gyro.

This remains wheel + gyro dead reckoning, not independent longitudinal ranging.
It does not reliably eliminate wheel-slip distance error. Expected marker loss is
permitted only in the already bounded insertion phase; it is not accepted during
visual alignment. Pickup still requires independent visual evidence and can
remain unverified when the marker is out of view after insertion.

## Combine the two branches for Ubuntu testing

The current working baseline is preserved by making a new checkout. The commands
below combine only Sushma's localisation package with the Imi branch. They do not
merge branches, write to GitHub or include the unfinished task-manager/MDP work.
Choose a new directory if the example directory already exists.

```bash
export GIT_SSH_COMMAND='ssh -i ~/.ssh/id_ed25519_github -o IdentitiesOnly=yes'
git clone --branch feature/Imi-Detection --single-branch \
  git@github.com:Wasam-Ma/Group17-Forklift.git \
  "$HOME/Group17_Forklift_Fused_Test" &&
cd "$HOME/Group17_Forklift_Fused_Test" &&
git fetch origin sushma-localisation-slam &&
git restore --source=FETCH_HEAD --worktree -- src/group17_localisation &&
source /opt/ros/lyrical/setup.bash &&
rosdep install --from-paths src --ignore-src -r -y --rosdistro lyrical &&
python3 -m unittest discover -s src/group17_localisation/test -v &&
python3 -m unittest discover -s src/group17_forklift/test -v &&
colcon build --symlink-install --base-paths src
```

Record `git rev-parse HEAD` (Imi) and `git rev-parse FETCH_HEAD` (Sushma) with the
test results. The restored package may appear as untracked/modified files in this
temporary checkout; keep it local. No `git push` is part of this procedure.

Close the previous simulation before launching a second world in this domain.
In **each** terminal, start with:

```bash
source /opt/ros/lyrical/setup.bash &&
source "$HOME/Group17_Forklift_Fused_Test/install/local_setup.bash" &&
export ROS_DOMAIN_ID=34
```

Then launch separately:

Terminal 1 — simulation, retaining the previously working VM rendering settings:

```bash
LIBGL_ALWAYS_SOFTWARE=true QT_QPA_PLATFORM=xcb \
ros2 launch group17_forklift sim.launch.py \
  sensors:=true pallet_marker:=true aruco:=false
```

Terminal 2 — local fusion only (no second SLAM node is needed for this local test):

```bash
ros2 launch group17_localisation ekf.launch.py
```

Terminal 3 — vision and local controller, initially disabled:

```bash
ros2 launch group17_forklift vision.launch.py \
  show_debug:=true require_navigation_release:=false
```

`require_navigation_release:=false` is only for this isolated test with no
navigation or other velocity publisher. Keep the default `true` when connecting
Keran's follower. Neither launching vision nor reaching fusion READY activates
motion by itself.

Terminal 4 — stationary checks:

```bash
ros2 topic echo /localisation/fusion_status std_msgs/msg/String --no-daemon
```

Wait for `state: READY`, `ready: true`, and `frame_id: docking_odom`. If it stays
WAITING/FAULT, inspect the reason; do not bypass it by subscribing directly to the
EKF prediction. After Ctrl+C, inspect feedback and the Camera 2 entry pose:

```bash
ros2 topic echo /localisation/odometry/filtered nav_msgs/msg/Odometry \
  --once --no-daemon --qos-reliability best_effort
ros2 topic echo /aruco/entry_pose geometry_msgs/msg/PoseStamped --once --no-daemon
```

Only after pose signs/range, lowered forks and the clear swept corridor are
confirmed, explicitly enable:

```bash
ros2 service call /docking/set_enabled std_srvs/srv/SetBool '{data: true}'
```

Inspect `/docking/status`; disable explicitly after a failed run before resetting
the pipeline:

```bash
ros2 service call /docking/set_enabled std_srvs/srv/SetBool '{data: false}'
```

The old generic `/odometry/filtered` name is replaced by an explicitly private
prediction topic and a guarded consumer topic. Old launch/test commands must be
updated. `odom_topic`, `odom_frame` and `require_fusion_health` are explicit Imi
parameters; there is no automatic fallback. A raw-source experiment would also
need valid covariance and an explicit health-check override, and would not test
wheel + IMU fusion. It is not the acceptance path above.

## Stationary retest after the input-forwarding correction

An observed failure briefly reached READY, then latched `filter: source_timeout`.
After that latch, raw wheel/IMU receive rates were about 82 Hz and the internal
EKF receive rate about 4 Hz. The old adapter also stopped sensor forwarding on
FAULT, so these post-fault rates cannot identify the original trigger. The
13 November fix removes that input/output coupling and adds first-fault timing;
it does not establish live acceptance or relax the timeout.

With the vehicle stationary, stop only the localisation launch, rebuild its
updated package, source the overlay, and restart that launch. Keep the existing
simulator and ROS_DOMAIN_ID; do not launch duplicate adapters, filters or SLAM
nodes. Observe the status for at least 30 wall seconds, rather than accepting a
single READY sample:

```bash
timeout 30s ros2 topic echo /localisation/fusion_status std_msgs/msg/String \
  --no-daemon --qos-reliability best_effort
```

`timeout` returning 124 at the end of this observation is expected. If a fault
appears, preserve `first_fault` and the launch logs before restarting again.
With no motion publisher active, compare raw inputs, adapter outputs and EKF:

```bash
timeout 15s ros2 topic hz \
  /drive_controller/odom /imu /localisation/odom /localisation/imu \
  /localisation/ekf_prediction \
  --wall-time --window 100 --qos-reliability best_effort
```

These are subscriber receive rates, not localisation accuracy measurements.
Verify raw and validated inputs continue together even while the guarded output
is locked. Do not tune the timeout just to mask an unexplained stall. Motion
testing remains conditional on a stable READY status and the checks below.

## Required live acceptance

1. Confirm dependencies, colcon installation, status heartbeat and covariance on
   Ubuntu 26.04 ARM64 / ROS 2 Lyrical / Gazebo Jetty.
2. Check private fused displacement and yaw during small straight/turn motions,
   including localisation started at a nonzero vehicle orientation.
3. Stop the IMU input while the EKF still predicts; confirm fusion leaves READY,
   docking stops, pickup remains false, and the system does not automatically
   resume when input returns. Measure the actual stop delay.
4. Exercise stale/repeated packets, stopped clock, invalid frames and lost status
   heartbeat without allowing another velocity publisher to mask the result.
5. Run the real pallet collision/insertion test and the separate visual pickup
   verification. This integration does not resolve close-range marker visibility.
6. Confirm the original `odom -> base_footprint` TF still has one publisher, then
   reconnect navigation/task handovers using their documented ownership rules.

The committed offline tests check numeric/state-machine and wrapper logic with
explicit ROS stubs. They do not run the real EKF, DDS, colcon or Gazebo physics.
