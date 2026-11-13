Latest local ArUco/task-manager integration (78 tests): [TEAM_ARUCO_INTEGRATION.md](TEAM_ARUCO_INTEGRATION.md). This local update has not been pushed to GitHub.

Pre-docking candidates and downloaded maps: [PRE_DOCKING_REVIEW.md](PRE_DOCKING_REVIEW.md).

Latest control-handoff update: see [DOCKING_HANDOFF.md](DOCKING_HANDOFF.md). Local SLAM integration: [LOCAL_INTEGRATION.md](LOCAL_INTEGRATION.md).

# MDP-KERAN — first runnable handoff

This package adds ROS interfaces and a differential-drive waypoint follower to the validated standalone MDP. No GitHub upload has been performed. Code comments and docstrings are in English.

## 1. Environment and contents

Test platform: Ubuntu 24.04 amd64, ROS 2 Jazzy, Python 3.12, Gazebo Sim 8.15.0. The team's source snapshot is `4350449` from Group17-Forklift. Its original reference is Lyrical/Jetty; `scripts/prepare_forklift.sh` makes an isolated Jazzy compatibility copy without changing that repository.

- `src/mdp_keran/`: ament_python package, planner, follower, synthetic fixture, launch files and parameters.
- `offline/`: standalone MDP/A* algorithms, deterministic/Bellman/Monte Carlo verification and plots.
- `scripts/validate_ros.py`: three ROS integration scenarios with a kinematic test plant.
- `scripts/validate_safety.py`: stale odometry, empty path and missing TF stop checks.
- `scripts/validate_forklift.py`: short live Gazebo tracking test, no fake odometry.
- `evidence/`: actual execution records, figures and results. See `HANDOFF_STATUS.md` for scope and blockers.

## 2. Dependencies and exact build

In a virtual-machine terminal:

```bash
sudo apt install python3-colcon-common-extensions python3-matplotlib python3-pytest \
  ros-jazzy-tf2-ros ros-jazzy-tf2-geometry-msgs \
  ros-jazzy-ros-gz ros-jazzy-gz-ros2-control ros-jazzy-ros2-control ros-jazzy-ros2-controllers
cd ~/桌面/MDP-KERAN
source /opt/ros/jazzy/setup.bash
colcon build --base-paths src
source install/setup.bash
```

Runtime planning uses Python's standard library plus ROS packages. Matplotlib/NumPy are only used for offline figures and evidence generation. Do not install a different Python/ROS distribution into the workspace. `build/`, `install/`, and `log/` are generated locally and are excluded from the handoff.

## 3. First run: no Gazebo or SLAM needed

Use an isolated ROS domain to avoid publishing fake odometry to the forklift:

```bash
cd ~/桌面/MDP-KERAN
source /opt/ros/jazzy/setup.bash
source install/setup.bash
export ROS_DOMAIN_ID=31
ros2 launch mdp_keran demo.launch.py scenario:=open
```

The synthetic map, goal and kinematic robot are supplied automatically. Stop with Ctrl+C before trying another case:

```bash
ros2 launch mdp_keran demo.launch.py scenario:=detour
ros2 launch mdp_keran demo.launch.py scenario:=unreachable
ros2 launch mdp_keran demo.launch.py scenario:=open algorithm:=astar
```

The last two commands are separate runs, not simultaneous. Inspect from a second sourced terminal with the same `ROS_DOMAIN_ID`:

```bash
ros2 topic echo /mdp/status
ros2 topic echo /mdp/follower_status
```

Automated evidence reproduction:

```bash
python3 -m unittest discover -s offline -v
PYTHONPATH="src/mdp_keran:$PYTHONPATH" python3 -m pytest -q src/mdp_keran/test
python3 scripts/validate_ros.py
python3 scripts/validate_safety.py
python3 offline/validate_mdp.py
```

`validate_ros.py` writes `evidence/ros_validation.png`, JSON trajectories and normal/failure logs; terminal output can be recorded with `python3 scripts/validate_ros.py 2>&1 | tee evidence/terminal_recording.txt`. Figures are accepted evidence for this handoff; no video is claimed.

## 4. Map, start and goal conventions

| Field | Convention |
|---|---|
| Map message | `nav_msgs/msg/OccupancyGrid` on `/map`, transient-local reliable QoS |
| Data | Row-major: `data[y*width+x]`; internal access `rows[y][x]`; cell `(x,y)` |
| Occupancy | −1 unknown; 0..100 known occupancy; ≥65 occupied by default |
| Unknown cells | Traversable, additional MDP cost 4; A* baseline uses geometric distance |
| Resolution | Metres per cell, positive; no conversion from millimetres |
| Origin | Position of grid corner, not cell centre; planar yaw supported; tilted maps rejected |
| World conversion | Cell centre = origin + yaw rotation × `((x+0.5)r,(y+0.5)r)` |
| Start | Latest odometry pose or optional PoseStamped input; transformed into map frame, then floored to a cell |
| Goal | `PoseStamped` on `/goal_pose`, transformed into the map frame; cell-center route ends at the exact requested position |
| Goal orientation | Final yaw is aligned before publishing docking_ready and releasing control |
| Actions | 8 neighbours; intended move 0.8, adjacent angular directions 0.1 each |
| Invalid actions | Intended collision, boundary crossing and diagonal corner cutting are excluded; slip collisions stay in place |
| Terminal reward | Enter goal +100, terminal V=0; normal step −1; collision −100; goal/collision replaces step reward |
| Footprint | Circular inflation; radius parameter is in metres; no continuous swept-footprint guarantee |

The start and goal must be inside the map and outside occupied/inflated cells. A goal enclosed by obstacles publishes `blocked_route` and an empty path. It does not manufacture a finite value for unreachable states.

A* has `cost_mode='steps'` for the deterministic p=1, gamma=1 correctness comparison. Production A* minimizes physical distance with diagonal edges sqrt(2) times cardinal edges. Equal shortest step counts do not require identical paths when ties exist.

## 5. ROS input/output contract

| Node | Topic | Type | Meaning |
|---|---|---|---|
| Planner input | `/map` | OccupancyGrid | SLAM or externally supplied map |
| Planner input | `/drive_controller/odom` | Odometry | Default live pose; Best Effort compatible |
| Planner input (alternative) | `/mdp/pose` | PoseStamped | Enable with `pose_source:=pose`; follower still requires forklift odometry |
| Planner input | `/goal_pose` | PoseStamped | Target; publish once after planner starts |
| Planner output | `/mdp/path` | nav_msgs/Path | Ordered world-coordinate cell centres plus exact goal endpoint; correct frame/stamp; latched and refreshed |
| Planner output | `/mdp/status` | std_msgs/String | success, blocked_route, invalid_start/goal, stale_pose/map, input_or_tf_error, not_converged, policy_cycle, waiting/planning states |
| Follower input | `/mdp/path`, `/drive_controller/odom` | Path, Odometry | Ordered route and actual robot pose |
| Follower output | `/drive_controller/cmd_vel` | TwistStamped | `base_footprint`; linear.x, angular.z, simulation-time stamp |
| Follower output | `/mdp/follower_status` | String | tracking, aligning_goal, docking_ready, control_released, no_path, stale_input, missing_tf, disabled |

The task manager must subscribe to `/mdp/status` and decide retry/abort. This handoff supplies the blocked-route signal; a task-manager state machine is not included. A new map/goal first clears the previous route; map updates and deviation outside the planned cell sequence trigger a fresh solve. Same-map timestamp refreshes do not restart solving. Non-success results remain empty, so the follower cannot continue an old route.

Planner and follower use TF to reconcile map and odom frames, querying the latest available transform. There is no hidden identity map→odom transform. A production localization/SLAM node must own that transform. TF age/covariance is not yet gated; receipt-time odometry watchdogs are implemented. Map QoS assumes the standard latched ROS map publisher; remap/reconfigure if a producer uses volatile-only QoS.

## 6. Follower behaviour and configuration

The follower rotates toward each waypoint, then advances with bounded proportional speed and heading correction. It processes waypoints in order without smoothing across obstacles. It is a simple rotate-and-track baseline, not Nav2, MPC or an obstacle-reactive controller.

Default production limits: 0.12 m/s, 0.5 rad/s (below the forklift's 0.4/0.7 interface limits). Default waypoint tolerance 0.08 m. Synthetic tests use 0.35 m/s to shorten test duration. While navigation owns control, stale odometry (0.7 s), stale path (2 s), empty path or missing TF results in repeated zero commands. At arrival the follower aligns yaw within 0.10 rad, sends a final zero and publishes docking_ready. It then stops all velocity publications until explicit SetBool reacquisition; shutdown after release is silent. See DOCKING_HANDOFF.md for the service contract. A steady-clock control timer keeps the watchdog active when simulated time pauses. The forklift also has its own 0.5 simulated-second command timeout.

Edit `src/mdp_keran/config/planner.yaml` and rebuild to persist configuration. For one run:

```bash
ros2 launch mdp_keran navigation.launch.py use_sim_time:=true algorithm:=mdp robot_radius:=1.03
```

`robot_radius=1.03` is provisional for the unloaded model (approximately 0.927 m geometric bound plus 0.10 m margin). Loaded dimensions and tracking error still require calibration. ROS ingestion adds half a cell diagonal to inflation to conservatively cover straight waypoint segments. Maps are conservatively pooled to `max_cells=2500`; unknown cells are blocked by default, and partial edge blocks are occupied. Unknown traversal is an explicit exploration option (`allow_unknown:=true`), not a safety guarantee. Live configuration uses a 15 s map reception timeout; standalone node default remains 0 for static-map use. Global re-solving still blocks the planner callback; the separate follower stops when the path expires. No real-time deadline is claimed. See `LOCAL_INTEGRATION.md` for current tested status.

## 7. Using the actual forklift

Do not run the synthetic demo/fixture in the forklift's ROS domain. Only one navigation/docking/manual controller should own `/drive_controller/cmd_vel`.

First make the compatible isolated model build (the repository stays unchanged):

```bash
cd ~/桌面/MDP-KERAN
bash scripts/prepare_forklift.sh ~/桌面/Group17-Forklift
```

Terminal A — actual Gazebo:

```bash
source /opt/ros/jazzy/setup.bash
source /tmp/mdp-keran-forklift-${UID}/install/setup.bash
export ROS_DOMAIN_ID=43 GZ_PARTITION=keran_handoff
export FASTRTPS_DEFAULT_PROFILES_FILE="$HOME/桌面/MDP-KERAN/src/mdp_keran/config/dds_udp.xml"
LIBGL_ALWAYS_SOFTWARE=true QT_QPA_PLATFORM=xcb ros2 launch group17_forklift sim.launch.py sensors:=true
```

The UDP profile avoids shared-memory discovery issues seen between isolated tool processes in this VM; all communicating terminals must use the same profile/domain. It is not a robot model change.

Terminal B — actual robot checks:

```bash
source /opt/ros/jazzy/setup.bash
source /tmp/mdp-keran-forklift-${UID}/install/setup.bash
export ROS_DOMAIN_ID=43 GZ_PARTITION=keran_handoff
export FASTRTPS_DEFAULT_PROFILES_FILE="$HOME/桌面/MDP-KERAN/src/mdp_keran/config/dds_udp.xml"
ros2 control list_controllers
ros2 run group17_forklift smoke_test.py --sensors --timeout 60
```

Terminal C — short unloaded tracking/release test toward odom (-0.2,0,0), immediately after resetting the original world to the starting pose:

```bash
cd ~/桌面/MDP-KERAN
source /opt/ros/jazzy/setup.bash
source install/setup.bash
export ROS_DOMAIN_ID=43 GZ_PARTITION=keran_handoff
export FASTRTPS_DEFAULT_PROFILES_FILE="$PWD/src/mdp_keran/config/dds_udp.xml"
python3 scripts/validate_forklift.py
```

This script uses live forklift odometry and launches the real planner/follower. It supplies an artificial local occupancy map with a pallet proxy and a goal at odom (0.2,0.0), not a SLAM-generated map. Do not use this map after moving objects or loading the forklift. The script rejects a starting position away from the original spawn.

For actual SLAM navigation, replace this test script with a map/localization source, then launch `navigation.launch.py` with `use_sim_time:=true`. Publish a goal in the map frame only after map and pose are valid:

```bash
ros2 topic pub --once /goal_pose geometry_msgs/msg/PoseStamped \
  '{header: {frame_id: map}, pose: {position: {x: 1.0, y: 0.0, z: 0.0}, orientation: {w: 1.0}}}'
```

These example coordinates are illustrative: select a free, inflated-map-valid pre-docking target for the actual scene. This package does not implement marker docking, lifting during navigation, map building, or pallet pickup.
