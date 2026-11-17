## Lift completion contract (17 November update)

The default post-insertion result is now `LIFTED`, confirmed by the existing lift-joint feedback after a lift command. It no longer requires a fully visible marker or `/task/pickup_ok`. `/task/lifted` and `/lift/status` report action completion, not independent pallet-retention verification. See [LIFT_COMPLETION.md](LIFT_COMPLETION.md) for the current contract; this supersedes older visual pickup-gate descriptions below.

# Shared ROS interfaces

ROS lengths use metres and angles use radians. The robot frame uses +X forward, +Y left and +Z up. Time-sensitive nodes use `use_sim_time:=true` and stamp data or commands with the simulation clock.

| Topic | Message type | Frame or meaning |
|---|---|---|
| `/clock` | `rosgraph_msgs/msg/Clock` | Dedicated bridge from `/world/forklift_world/clock` |
| `/drive_controller/cmd_vel` | `geometry_msgs/msg/TwistStamped` | `base_footprint`, use `linear.x` and `angular.z` |
| `/drive_controller/odom` | `nav_msgs/msg/Odometry` | `odom` parent and `base_footprint` child |
| `/lift_controller/joint_trajectory` | `trajectory_msgs/msg/JointTrajectory` | `fork_lift_joint` displacement above its lowest position |
| `/joint_states` | `sensor_msgs/msg/JointState` | Wheel, caster and lift feedback |
| `/scan` | `sensor_msgs/msg/LaserScan` | `lidar_link`, 360 samples at 10 Hz, 0.08 to 15 m |
| `/imu` | `sensor_msgs/msg/Imu` | `imu_link`, 100 Hz |
| `/camera1/image_raw`, `/camera2/image_raw` | `sensor_msgs/msg/Image` | Corresponding optical frame, 640 × 480 RGB at 10 Hz |
| `/camera1/camera_info`, `/camera2/camera_info` | `sensor_msgs/msg/CameraInfo` | Match the corresponding image stream and optical frame |

The camera, LiDAR and IMU bridge uses sensor-data QoS. Use a compatible Best Effort subscriber. Subscribe to the published CameraInfo for the intrinsics. Camera 1 is fixed to the chassis. Camera 2 moves with the fork carriage.

## Transform owners

| Transform | Publisher |
|---|---|
| `map → odom` | Mapping or localisation node selected during integration. The baseline starts without this transform. |
| `odom → base_footprint` | `drive_controller` in the baseline. |
| `base_footprint → base_link` | `robot_state_publisher`, fixed height offset 0.2 m. |
| `base_link → fork_carriage_link`, wheel and caster transforms | `robot_state_publisher` using `/joint_states`. |
| Chassis or carriage to sensor mount and optical frames | `robot_state_publisher` from the robot description. |

Use one publisher for each TF edge. The initial localisation experiments can publish EKF estimates without TF while keeping the drive controller's transform. Agree an explicit change of ownership before enabling an EKF transform for the same edge. Run the simulation launch by itself for live control. The display launch is the independent joint-slider view.

## Control handoff

- Send velocity commands continuously while moving. Limits are ±0.4 m/s and ±0.7 rad/s, with a 0.5 s simulation-time command timeout. Navigation and docking should take turns owning the velocity command.
- The lift command is displacement from the low position, 0 to 0.40 m. Approximate fork top height is `0.091 + displacement` m. Verify the returned joint position before advancing the task state.
- `ros2 run group17_forklift drive.py --linear 0.05 --seconds 3` sends a short manual command. Its duration uses wall time, so measure distance from feedback.
- `ros2 run group17_forklift lift.py 0.10` commands a 0.10 m lift and waits for joint feedback.
- The launch generates the active controller and bridge parameters from `tools/model.py` and `config/robot_parameters.json`. It logs the generated files' location. The files under `config/` also include reference YAML for inspection.

See the controller documentation for the command and feedback definitions. [ROS 2 Lyrical diff_drive_controller](https://control.ros.org/lyrical/doc/ros2_controllers/diff_drive_controller/doc/userdoc.html)

## Docking insertion completion (17 November 2026)

See [Docking R3](DOCKING_R3.md). After an accepted 25 cm visual handover,
bounded fused-odometry travel completes INSERT and publishes `/task/insertion_ok`
without requiring marker visibility. This is separate from `/task/pickup_ok`.
