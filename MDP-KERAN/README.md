> Publication note: see [GITHUB_MDP_UPDATE_20261113.md](GITHUB_MDP_UPDATE_20261113.md) for the subsequent authorized mdp upload. Offline evidence below retains its original scope.

# Keran / Kieran — MDP navigation module

Latest paired-map checks: [PAIRED_MAP_REVIEW_20261113.md](PAIRED_MAP_REVIEW_20261113.md). Earlier algorithm/interface evidence: [CONTINUATION_20261113.md](CONTINUATION_20261113.md).

The current source is top-level `src/mdp_keran/`. The nested old `MDP-KERAN-handoff/` is obsolete. Changes after remote mdp commit `826815ce` are local only. No upload or merge is performed by this package.

## Build on ROS 2 Jazzy

```bash
cd ~/桌面/MDP-KERAN
source scripts/local_env.sh
colcon --log-base local_integration/log build --base-paths src \
  --build-base local_integration/build --install-base local_integration/install
source scripts/local_env.sh
```

Dependencies: ROS 2 Jazzy, colcon, tf2_ros, tf2_geometry_msgs, nav_msgs, geometry_msgs, std_msgs, std_srvs; offline figures/tests additionally use the packages in requirements.txt. Team model/SLAM/vision overlays are separate dependencies and may need isolated Jazzy compatibility changes.

## Production launch

Use the real simulation's ROS_DOMAIN_ID. Do not launch a second follower or a synthetic plant in that domain.

```bash
# Start disabled to inspect real inputs. No goal is approved in this handoff.
ros2 launch mdp_keran navigation.launch.py use_sim_time:=true enabled:=false footprint_profile:=unloaded
# For a separately approved loaded route, select footprint_profile:=loaded (radius 1.16 m).
```

Production radius floors: unloaded 1.03 m, loaded 1.16 m. A robot_radius override can only enlarge the selected profile. Both profiles include a provisional 0.10 m combined engineering allowance; it has not been calibrated. ROS adds planning-grid resolution / sqrt(2) separately. Profiles enclose fixed geometry under yaw rotation; shifted loads, tracking error and continuous motion still need live validation. Unknown cells are blocked by default.

## Interfaces

| Direction | Interface | Type / meaning |
|---|---|---|
| Input | /map | nav_msgs/OccupancyGrid; conservative pooling to at most 2500 planning cells |
| Input | /drive_controller/odom | nav_msgs/Odometry; converted by TF into map |
| Input | /goal_pose | geometry_msgs/PoseStamped; exact final XY and yaw retained |
| Output | /mdp/path | nav_msgs/Path; empty when invalidated |
| Output | /mdp/status | std_msgs/String; includes blocked_route and stale/input errors |
| Output | /drive_controller/cmd_vel | geometry_msgs/TwistStamped |
| Output | /mdp/follower_status | docking_ready means arrived and released; control_released alone does not mean arrived |
| Service | /mdp/follower/set_control | std_srvs/SetBool; false releases, true explicitly reacquires |
| Optional bridge | /task/navigation_done | std_msgs/Bool; correlated to a current goal/path/tracking event |
| Optional abort bridge | /mdp/docking_abort_status | Requests docking disable on TIMEOUT/IDLE/DONE; reports unconfirmed if no acknowledgement |
| Optional guard | /mdp/aruco_valid | std_msgs/Bool; marker visibility + fresh TF; not pickup verification |

On arrival the follower aligns yaw, emits one final zero, then no velocity publications. Map/goal/path changes cannot acquire released control. Every received task state except NAVIGATE releases it; reacquisition is denied in non-navigation states. Docking must be disabled before explicit reacquisition. The optional team_interfaces launch also runs a docking abort bridge; start it before the task manager. It only requests docking disable and reports unconfirmed service outcomes. There is no global speed mux. The optional task bridge requires both goal and path in the same map frame and a current tracking/alignment event. Publish a new current goal after NAVIGATE; retained goals and zero-distance immediate arrivals are not a mission-ID protocol.

## Independent verification

Run synthetic tests only in an isolated domain. Commands and full evidence are in the continuation report.

```bash
source scripts/local_env.sh
export ROS_DOMAIN_ID=191
PYTHONPATH="$PWD/src/mdp_keran:$PYTHONPATH" python3 -m pytest -q src/mdp_keran/test offline
python3 offline/validate_mdp.py --trials 1000 --output evidence/review_20261113/algorithm
python3 offline/compare_planners.py --output evidence/review_20261113/algorithm/paths
python3 scripts/review_navigation_geometry.py
python3 scripts/validate_current_docking.py
python3 scripts/validate_team_interfaces.py
python3 scripts/validate_launch_profiles.py
python3 scripts/package_handoff.py
```

The MDP core uses only the Python standard library. Actions are eight directions; probabilities default to 0.8/0.1/0.1; collision stays in place with -100, entering the terminal goal gives +100, ordinary step -1 plus configured unknown/proximity costs. Intended collision and diagonal corner-cutting actions are excluded. Offline experiments explicitly permit unknown cells to study their cost; production ingestion blocks unknown cells. Equal-step A* is used for the deterministic p=1, gamma=1 proof; geometric A* is used in the shared-slip comparison.

The older saved maps have no usable center cells under the current conservative settings. The new paired map has 398 unloaded / 364 loaded usable planning cells, but B pre-placement and withdrawal endpoints are blocked. Its single world/map pair remains provisional; see the paired-map report. The current follower is forward-only and cannot execute a fixed-yaw withdrawal by receiving a rearward goal. Real SLAM pre-docking navigation, physical docking takeover, loaded transport, placement, three-world mission trials and the 80% complete-transport target remain unaccepted. Historical records are preserved separately from new evidence.
