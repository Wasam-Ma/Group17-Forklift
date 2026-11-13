Current verified status and commands: [CONTINUATION_20261113.md](CONTINUATION_20261113.md). The material below is the historical 2026-11-10 record; use the current report for footprint profiles, updated docking interfaces and blockers.

# Follower control handoff — local update, 2026-11-10

## Requirement audit

- W6 /map and robot pose input: implemented. Input is OccupancyGrid on /map and Odometry on /drive_controller/odom, transformed into the map frame through TF. Path output is nav_msgs/Path on /mdp/path.
- W6 downsampling: implemented, conservative pooling to at most 2500 planning cells. Obstacles and unknown regions are preserved. Unknown traversal defaults to disabled.
- W6 path follower: implemented, differential-drive rotate-and-track controller. It now also aligns final yaw, then releases the velocity topic.
- Docking handoff: corrected. Previously the follower published zero velocity continuously after arrival and again on shutdown. It now publishes one final zero, relinquishes ownership, then publishes no further velocity messages, including zero.
- Agreed pre-docking route: pending. The team has not yet supplied/confirmed the pallet position, approach direction and final goal. Synthetic test coordinates must not be used as the team's agreed goal.

## Runtime contract

Command topic: /drive_controller/cmd_vel, geometry_msgs/TwistStamped.
Status topic: /mdp/follower_status, std_msgs/String, reliable + transient-local depth 1.
Control service: /mdp/follower/set_control, std_srvs/SetBool.

| Status | Meaning | Task-manager action |
| --- | --- | --- |
| tracking | Following the current route | Keep docking inactive |
| aligning_goal | Final position reached; aligning final yaw | Keep docking inactive |
| docking_ready | Position/yaw tolerances satisfied, final zero sent, follower has released control | Start docking for this route |
| control_released | Explicit release service completed; arrival is not implied | Docking may own commands if its own prerequisites hold |
| disabled | Navigation is disabled and does not publish velocity | No arrival guarantee |
| no_path / stale_input / missing_tf | Navigation owns control but is stopped due to missing/invalid inputs | Handle failure; do not infer arrival |

Default tolerances: 0.08 m position, 0.10 rad final yaw. Set goal_yaw_tolerance in config/planner.yaml as agreed. The final path position now preserves the requested goal coordinates instead of only the grid-cell center. Goal/map changes do not restart a released follower.

The status is latched: a task manager must associate docking_ready with the navigation route it started, rather than treating an old retained status as a fresh arrival. Subscribe before starting the route and track its tracking/aligning/ready transitions. This module does not implement a global command mux or arbitrate arbitrary third-party controllers.

## Exact commands

Build and load this local version:

```bash
cd ~/桌面/MDP-KERAN
source scripts/local_env.sh
colcon --log-base local_integration/log build --base-paths src --build-base local_integration/build --install-base local_integration/install
source scripts/local_env.sh
```

With the forklift and SLAM already running in the same ROS domain:

```bash
ros2 launch mdp_keran navigation.launch.py use_sim_time:=true enabled:=true
```

Use the same environment in each terminal. local_env.sh defaults to ROS_DOMAIN_ID=87; match the running simulation. Do not run a second follower or synthetic fixture against the live forklift.

Publish the actual agreed goal, replacing X, Y, YAW_RAD with verified numbers:

```bash
python3 scripts/send_goal.py --x X --y Y --yaw YAW_RAD --frame map --ros-args -p use_sim_time:=true
```

Observe the release signal (transient-local also retrieves the latest status):

```bash
ros2 topic echo /mdp/follower_status std_msgs/msg/String --qos-durability transient_local --qos-reliability reliable
```

For an explicit handover before natural arrival, stop navigation through the service and wait for success before enabling docking:

```bash
ros2 service call /mdp/follower/set_control std_srvs/srv/SetBool '{data: false}'
```

After natural arrival, docking_ready already acknowledges release; an extra release call is unnecessary and changes the status to control_released.

For another navigation leg: first stop docking and ensure its command publisher is inactive, send the next goal and verify /mdp/path matches it, then explicitly reacquire:

```bash
ros2 service call /mdp/follower/set_control std_srvs/srv/SetBool '{data: true}'
```

Acquisition enables the follower and clears its cached path. It waits for a fresh /mdp/path message (the planner republishes the valid current route). Merely setting enabled=true, receiving a new path, or receiving a map does not reacquire after release. Starting with enabled=false produces no velocity publications. Disabling while active sends a final zero and then stays silent. Docking must be stopped before true is called.

## How to agree on a pre-docking goal

1. Use the same saved map / live map coordinate frame. Identify the pallet pocket entrance and the direction the forklift should face when approaching it. Marker orientation may need conversion to this approach direction.
2. Choose a robot-base stopping point in front of the entrance, accounting for base-to-fork-tip distance, approach gap, docking capture range, and the calibrated footprint. The target is the robot base pose, not the pallet marker pose.
3. If the entrance position is (xp, yp) and the approach heading is theta, a candidate is (xp-d*cos(theta), yp-d*sin(theta), theta). The distance d must be agreed from geometry and docking requirements, not assigned an arbitrary constant.
4. Verify the candidate and its approach corridor lie in known free space after inflation. Validate the route with docking inactive, including final yaw. RViz 2D Goal Pose can publish the candidate; `ros2 topic echo /goal_pose --once` displays the selected pose, including the quaternion.
5. Record the map file/revision, resolution/origin, robot start, pallet pose, goal x/y/yaw and tolerances together. Current saved maps with the conservative footprint had no usable centers; mapping/footprint calibration is still needed before claiming this acceptance test.

## Reproducible test (synthetic goal, not the agreed team goal)

```bash
cd ~/桌面/MDP-KERAN
source scripts/local_env.sh
export ROS_DOMAIN_ID=88
python3 -B scripts/validate_docking_handoff.py
```

This starts production planner/follower classes as ROS nodes plus a labelled kinematic plant, 120x120 map at 0.05 m, and an explicit nonidentity map→odom transform. Test goal: map (3.125, -0.375, pi/2). It checks route arrival, final yaw, the final zero, complete absence of follower publications during docking, no reacquisition on map/goal updates, silent shutdown after release, and explicit service reacquisition/release. The docking publisher is a test stub, not visual docking.

Evidence: evidence/docking_handoff/result.json and handoff.png; terminal log: evidence/handoff-terminal.log. Both zero and nonzero follower publications are counted directly before forwarding onto the real ROS topic. This proves application publication silence; it does not provide distributed delivery-order guarantees between unrelated controllers. The final stop may still be in transit when a status is received; allow the controller's stop to settle, or use a command mux for stronger arbitration.

Additional regressions:

```bash
export PYTHONPATH="$PWD/src/mdp_keran:$PWD/offline:$PYTHONPATH"
python3 -B -m pytest -s -p no:cacheprovider offline src/mdp_keran/test -q
python3 scripts/validate_safety.py
python3 scripts/validate_ros.py
```

Each integration script must run in an otherwise unused ROS domain. The updated historical Gazebo tracking script uses the clearly labelled artificial local map and a short goal behind the initial robot (-0.2,0,0 in odom), avoiding the enlarged footprint's pallet clearance restriction. This is not the agreed pallet pre-docking route.
