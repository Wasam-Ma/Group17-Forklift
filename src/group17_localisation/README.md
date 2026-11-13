# Group 17 Forklift — Localisation and SLAM

The package provides local wheel/IMU fusion using robot_localization, plus LiDAR
mapping with slam_toolbox. The 12 November update adds validated, health-gated
feedback for Imi's relative docking controller.

The mapping-delivery update adds read-only map saving, source/TF observation,
coverage review and an isolated Lyrical/Jetty procedure. Start with
[the mapping handoff](../../docs/MAPPING_HANDOFF.md). These tools prepare live
validation; the preliminary maps are not replaced or approved automatically.

See [the combined fusion/docking instructions](../../docs/FUSED_DOCKING.md) for
the exact cross-branch checkout, Lyrical build, launch and acceptance procedure.

## Topics and frames

| Topic | Type | Purpose |
| --- | --- | --- |
| /drive_controller/odom | nav_msgs/msg/Odometry | Wheel input, odom -> base_footprint |
| /imu | sensor_msgs/msg/Imu | Gyro input, imu_link |
| /localisation/odom | nav_msgs/msg/Odometry | Validated wheel velocity; unknown covariance receives a provisional value |
| /localisation/imu | sensor_msgs/msg/Imu | Validated gyro; unknown covariance receives a provisional value |
| /localisation/ekf_prediction | nav_msgs/msg/Odometry | Internal EKF prediction in docking_odom; not a health indication |
| /localisation/odometry/filtered | nav_msgs/msg/Odometry | Guarded feedback for local relative docking |
| /localisation/fusion_status | std_msgs/msg/String | JSON readiness, fault reason, private frame and ROS timestamp |
| /scan | sensor_msgs/msg/LaserScan | LiDAR scan for SLAM |
| /map | nav_msgs/msg/OccupancyGrid | SLAM map |

Original map resolution is retained. The planner can handle conservative
pooling; 2,500 cells is its internal computational budget, not a required size
for Sushma's saved SLAM map. Unknown space remains unknown/blocked for review.

The EKF fuses forward wheel velocity and IMU yaw rate in 2D. It uses an arbitrary
private integration origin, **docking_odom**, and **publish_tf: false**. Imi's
insertion controller uses displacement/yaw relative to its starting sample;
this output is not a global map pose.

The established TF chain is unchanged:

- map -> odom: SLAM Toolbox.
- odom -> base_footprint: differential-drive controller, once only.
- Physical robot/sensor/fork transforms: Robot State Publisher.

SLAM still uses the drive-controller TF, not the local EKF's private pose. This
update does not migrate the global localisation architecture.

## Guard and covariance policy

The covariance adapter now also validates frames, finite measurements, covariance
and time. All three streams (wheel, IMU, filter prediction) must stay fresh for
0.5 s before READY. The default source timeout is 0.35 s on both wall arrival time
and ROS message age. Duplicate/old stamps cannot refresh freshness. A steady
clock checks the pipeline even if the simulation clock stops.

After READY, losing or rejecting any source latches FAULT and stops forwarding
the consumer estimate. Recover while stopped by restarting localisation and
resetting/restarting docking. The filter may keep predicting, which is why the
internal prediction topic must never bypass the guard.

The 13 November correction separates sensor forwarding from that consumer
lockout. Valid, fresh, increasing wheel/IMU measurements continue to reach the
EKF after a FAULT; stale, future, repeated or malformed inputs remain rejected.
This avoids starving the EKF because its consumer watchdog tripped. It does not
automatically reopen the guarded feedback. `fusion_status.first_fault` freezes
the first fault's source, reason, and last observed per-source wall/ROS ages.
For a timeout, its `wall_timeout` and `ros_timeout` flags distinguish an arrival
gap from an old measurement stamp. The first snapshot is also logged once.

The observed post-fault EKF receive rate of about 4 Hz is not proof of the
original timeout cause: the previous adapter stopped feeding the EKF after
locking out. Run the stationary retest in docs/FUSED_DOCKING.md before motion.
The 0.35 s timeout and 0.5 s warmup are unchanged.

Existing valid nonzero source covariance is retained. Entirely zero covariance
gets the existing **provisional** fused-component variance:

- Forward velocity: 0.0025 (m/s)^2.
- IMU yaw rate: 0.0004 (rad/s)^2.

These are assumed values, not measured noise or accuracy guarantees. Unavailable
IMU angular velocity (-1 sentinel), nonfinite, nonsymmetric and indefinite
covariance are rejected. The EKF output itself must provide valid covariance.

## Build and launch

The target integration environment is Ubuntu 26.04 ARM64 / ROS 2 Lyrical /
Gazebo Jetty. Install declared dependencies with rosdep, then:

```bash
source /opt/ros/lyrical/setup.bash &&
colcon build --symlink-install --base-paths src &&
source install/local_setup.bash
```

Run the simulator in a separate terminal using its tested rendering settings.
For local fusion without a second mapping node:

```bash
ros2 launch group17_localisation ekf.launch.py
```

For the existing fusion-plus-mapping launch:

```bash
ros2 launch group17_localisation localisation.launch.py
```

For SLAM only when the EKF is already running:

```bash
ros2 launch group17_localisation mapping.launch.py
```

Choose one localisation launch, not both: the combined launch already includes
the EKF/adapter. Source the same overlay and ROS_DOMAIN_ID in all terminals.

## Tests and evidence

```bash
python3 -m unittest discover -s src/group17_localisation/test -v
```

The added tests run without ROS and explicitly stub ROS wrapper types. They check
covariance and health-gate failure behaviour, including IMU loss while predictions
continue. They do not prove the actual EKF, colcon installation or Gazebo control
has passed. New offline evidence is recorded under docs/evidence.

Earlier author-reported tests established sensor publication, EKF output on the
old /odometry/filtered topic, SLAM map publication, TF visibility, simple motion,
RViz display and saved preliminary maps. Those tests predate this new guarded
feedback path and must not be counted as its runtime acceptance. Existing maps
remain preliminary, not navigation-ready approvals.

## Remaining scope

- Run the combined Lyrical/Jetty acceptance in docs/FUSED_DOCKING.md.
- Run docs/MAPPING_HANDOFF.md to expand coverage, save a fresh map/pose/TF
  handoff and jointly validate the pre-docking/B route with Keran.
- Measure localisation/heading error and calibrate uncertainty assumptions.
- Maintain the existing global TF ownership; do not enable another odom TF.
- Wheel/gyro integration does not independently measure longitudinal slip.
- Resolve visibility or alternative load evidence before claiming pickup success.


