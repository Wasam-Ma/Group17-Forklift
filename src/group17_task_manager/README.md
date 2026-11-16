> Integration note: mock_inputs is now false by default. Use mock_inputs:=true explicitly for the synthetic demo. This v1 does not yet activate docking or implement transport/placement.

# group17_task_manager — task state machine (first version)

```
NAVIGATE → DOCK → CONFIRM_INSERTION → LIFT → VERIFY_PICKUP → DONE
                (any stage too slow) → TIMEOUT: zero velocity, mission aborted
```

## Real vs mocked interfaces

| Topic | Type | Status |
|---|---|---|
| `/lift_controller/joint_trajectory` | `trajectory_msgs/JointTrajectory` | **REAL** — lift command (`fork_lift_joint`) |
| `/joint_states` | `sensor_msgs/JointState` | **REAL** — lift reached height? |
| `/drive_controller/cmd_vel` | `geometry_msgs/TwistStamped` | **REAL** — zero velocity on timeout / done |
| `/task/navigation_done` | `std_msgs/Bool` | **[MOCK]** until MDP planner + path follower |
| `/task/docking_done` | `std_msgs/Bool` | **[MOCK]** until docking controller |
| `/task/insertion_ok` | `std_msgs/Bool` | **[MOCK]** until insertion check |
| `/task/pickup_ok` | `std_msgs/Bool` | **[MOCK]** until vision pickup verification |
| `/task/state`, `/task/failure` | `std_msgs/String` | Output |

With `mock_inputs:=true` (default) the node publishes each mocked input itself after
`mock_delay` s and logs `[MOCK]`. A real module can publish the same topic instead.

## Build

Copy this folder into `src/` next to `group17_forklift`, then:

```bash
colcon build --packages-select group17_task_manager
source install/setup.bash
```

## Demo 1 — successful sequence (lift is real)

```bash
# terminal 1: the forklift simulation, as in the main README
# terminal 2:
ros2 launch group17_task_manager task_manager.launch.py
```

Expected: states go through to `DONE` and the forks rise to 0.10 m in Gazebo.

## Demo 2 — timeout stops the forklift

```bash
ros2 launch group17_task_manager task_manager.launch.py mock_fail_stage:=DOCK timeout_dock:=10.0
# optional, to see the robot is held still:
ros2 topic echo /drive_controller/cmd_vel
```

Expected: `timeout in DOCK after 10.0 s`, state `TIMEOUT`, zero velocity published continuously.
`mock_fail_stage:=LIFT` gives a lift timeout instead.

## Parameters

`mock_inputs`, `mock_delay`, `mock_fail_stage`, `lift_joint` (`fork_lift_joint`), `lift_height` (0.10 m),
`lift_move_time` (3 s), `lift_tolerance` (0.01 m), `timeout_navigate/dock/confirm_insertion/lift/verify_pickup`.

