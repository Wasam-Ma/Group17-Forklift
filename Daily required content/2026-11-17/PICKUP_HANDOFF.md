# Automatic insertion -> lift -> loaded-navigation request

This is a real-interface segment, not a complete transport mission. It uses the
validated integration docking controller, not Imi's restored 12-Nov detector.
No autonomous exploration, B navigation, lowering or withdrawal is claimed.

## Sequence and ownership

1. Launch `pickup_handoff.launch.py`. It remains IDLE and causes no movement.
2. After navigation arrival, call `/task/pickup_handoff/set_enabled` (SetBool true).
   Requires fresh healthy DISABLED docking status and an advancing simulation clock.
3. Await successful `/mdp/follower/set_control` false, then request docking true.
4. Witness a NEW docking run in ALIGN/INSERT. Only that run's DONE + inserted=true
   can proceed. Cached DONE, Bool insertion topics and marker visibility cannot lift.
5. Await successful docking false, then send a single 0.10 m lift trajectory.
6. Require new joint feedback after the command, within 5 mm of target, stable for
   0.2 simulation seconds; reject old, nonfinite and reordered feedback. Clock,
   feedback, service and docking watchdogs abort on failure. No automatic retry.
7. Publish `/task/transport_request` (std_msgs/String JSON), state
   TRANSPORT_REQUESTED, ready=true, matching docking run_id. Keep controllers released.

Only ONE task manager may run: do not run the older `task_manager` alongside this
node. It publishes `/task/state` and will otherwise conflict. The existing
`lift_completion` observer may remain running; it does not command the lift.
Cancel with SetBool false. Cancellation stops driving and requests both controller
releases; an already issued lift trajectory may finish. Restart this sequencer
for a new transaction. Never automatically retry after a failure.

## Keran's receiver contract (still to connect)

Request contains run_id, ready, inserted, lifted, lift_target_m,
required_footprint_profile=loaded, destination=B, navigation_started=false.
`goal_pose` and `frame_id` are deliberately null: the green B zone is a PALLET
placement reference, not a base goal. Convert the measured carried-pallet offset
and validate the current map, loaded footprint, heading and route first.

Consume only a fresh ready=true request for a previously unhandled run_id; do not
interpret repeated heartbeat publications as new missions. Cancel/ready=false,
stale feedback or changed run revokes the request. No retained request is replayed
on startup. This node keeps `/task/state` outside NAVIGATE so the current follower
cannot acquire control. A future integrated transport owner must explicitly take
over the task-state publisher and publish NAVIGATE before acquiring the follower;
merely listening to this request must not enable motion. This segment ends at the
request and does not implement that owner transition.

`lifted` means insertion plus completed joint lift action, as agreed. It does not
independently verify pallet retention and never asserts `/task/pickup_ok`.

## Ubuntu 26 / Lyrical: one fresh run

Close old simulation/vision/navigation/task launch terminals with Ctrl+C first.
Update/build once in terminal 1 (preserve local work; do not pop older repair stash):

```bash
source /opt/ros/lyrical/setup.bash
cd "$HOME/Group17_Integration_Lyrical_Test"
git status --short
# If status lists local changes, preserve them before pulling:
# git stash push --include-untracked -m "Before automatic pickup handoff"
GIT_SSH_COMMAND="ssh -i $HOME/.ssh/id_ed25519_github -o IdentitiesOnly=yes" git pull --ff-only origin integration/lyrical-jetty && bash build.sh
```

Run this environment block in EACH terminal before its command:

```bash
source /opt/ros/lyrical/setup.bash
source "$HOME/Group17_Integration_Lyrical_Test/install/setup.bash"
export ROS_DOMAIN_ID=34
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export FASTDDS_BUILTIN_TRANSPORTS=LARGE_DATA
export QT_QPA_PLATFORM=xcb
export LIBGL_ALWAYS_SOFTWARE=1
```

Terminal 1, simulation/localisation (do not start another simulation):

```bash
ros2 launch group17_forklift integration.launch.py large_room:=true closed_room:=true gui:=true rviz:=false vision:=false navigation:=false fusion_wall_timeout:=0.75
```

Terminal 2, vision and docking:

```bash
ros2 launch group17_forklift vision.launch.py show_debug:=true fusion_wall_timeout:=0.75
```

Terminal 3, navigation started DISABLED (provides the release service):

```bash
ros2 launch mdp_keran navigation.launch.py enabled:=false
```

Terminal 4, new sequencer (remains idle):

```bash
ros2 launch group17_task_manager pickup_handoff.launch.py
```

Terminal 5, start once at the fixture's aligned starting pose, then show data:

```bash
ros2 service call /task/pickup_handoff/set_enabled std_srvs/srv/SetBool "{data: true}"
timeout --signal=INT 120s ros2 topic echo /task/pickup_handoff_status std_msgs/msg/String --field data --full-length --no-daemon --qos-reliability best_effort
```

Expected final: TRANSPORT_REQUESTED, ready=true, inserted=true, lifted=true,
navigation_started=false. The forklift lifts automatically and remains still.
Paste final status or FAILED reason. To cancel:

```bash
ros2 service call /task/pickup_handoff/set_enabled std_srvs/srv/SetBool "{data: false}"
```

The 10 m fixture preserves the 1.55 m initial pallet-relative geometry; starting
here exercises docking/lifting, not autonomous navigation arrival or discovery.

## Validation

11 deterministic offline core tests cover stale/completed run rejection,
release acknowledgement, health faults, post-command joint settling, wrong height,
reordered feedback, cancellation/late response, run changes and lift loss.
Python syntax checked for both integration variants. No ROS/DDS/Gazebo live run or
Jazzy runtime acceptance is claimed by this change. Ubuntu live acceptance pending.
