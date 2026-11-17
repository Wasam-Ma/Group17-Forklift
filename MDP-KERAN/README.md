# Keran / Kieran — MDP navigation module

Latest publication: [code, map files and build instructions](GITHUB_MDP_B_COVERAGE_20261118.md).

Latest B coverage and actual empty-fork arrival: [B_COVERAGE_READINESS_20261118.md](B_COVERAGE_READINESS_20261118.md). Observed map coverage now clears B and the reference loaded route. One actual Gazebo MDP arrival passed: 4.78 cm / 5.52° world error, stopped/released, zero later velocity commands. New map and serialized SLAM files are in `maps/large_room_covered_20261118/`. The tested Planner uses collision-checked path simplification; loaded transport and pallet placement remain unaccepted. See the new publication receipt for code and files.

Latest publication: [code, files and build instructions](GITHUB_MDP_TRANSPORT_REGISTRATION_20261118.md).

Earlier local world/map registration work: [WORLD_MAP_REGISTRATION_20261118.md](WORLD_MAP_REGISTRATION_20261118.md). A new actual 10×10 Gazebo/SLAM session passed three-position exact-time local registration (0.574 m baseline, maximum 7.6 mm sample residual). The read-only `record_registration` tool is included. This archived transform is session-specific. The supplied peer load implies a 1.23 m envelope; B remains blocked by 530 unknown cells in the new map. No loaded motion was approved.

Latest 10x10 transport update: [TRANSPORT_B_HANDOFF_20261118.md](TRANSPORT_B_HANDOFF_20261118.md), with a ready-to-send [Imi message](IMI_TRANSPORT_MESSAGE_20261118.md). The loaded adapter consumes `/task/transport_request`, computes the placement-base goal and confirms stop/release. Use `loaded_transport.launch.py` and `large_room_transport.json` for this scene. The older `scene_waypoints.json` and default `scene_goals` registry describe the small historical fixture. Registration now passes in a separate archived local session; B coverage and actual carried-pose evidence still prevent motion approval. Parking is preview-only.

Previous published navigation-only update: [KERAN_IMI_HANDOFF_20261117.md](KERAN_IMI_HANDOFF_20261117.md), with a ready-to-send [Imi message](IMI_MESSAGE_20261117.md). Transport states, profile guards, docking-compatible candidates and map-bound goal previews are included in this publication. Joint Gazebo/loaded acceptance remains pending; Nov 14 physics evidence applies to its original code version.

Latest scene-frame correction and actual local Gazebo evidence: [WAYPOINT_READINESS_20261114.md](WAYPOINT_READINESS_20261114.md). A newly selected safe preapproach and the Point B vehicle preplacement passed unloaded physics navigation, final pose, stop and release checks. Legacy Candidate A/B remain unaccepted ordinary navigation stops. Loaded transport, placement and reverse withdrawal remain pending.

Latest local navigation contract: [NAVIGATION_CONTRACT_20261114.md](NAVIGATION_CONTRACT_20261114.md).

Latest known-space exploration provider and coverage lifecycle: [EXPLORATION_POLICY_20261114.md](EXPLORATION_POLICY_20261114.md). It publishes proposals only; task-manager execution integration and actual SLAM observations remain pending.

Earlier paired-map checks: [PAIRED_MAP_REVIEW_20261113.md](PAIRED_MAP_REVIEW_20261113.md). Earlier algorithm/interface evidence: [CONTINUATION_20261113.md](CONTINUATION_20261113.md).

The current source is top-level `src/mdp_keran/`. The nested old `MDP-KERAN-handoff/` is obsolete. The Nov 17 interface update is published on `mdp`; see [publication and build instructions](GITHUB_MDP_INTERFACES_20261117.md). Its previous published baseline is `e7a548e`. This branch keeps the package at `MDP-KERAN/src/mdp_keran/`; integration branches use root-level `src/mdp_keran/`. No main merge is included.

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
# The default is disabled. Inspect the current scene/session before acquiring control.
ros2 launch mdp_keran navigation.launch.py use_sim_time:=true enabled:=false footprint_profile:=unloaded
# For a separately approved loaded route, select footprint_profile:=loaded (radius 1.16 m).
```

Production radius floors: unloaded 1.03 m, loaded 1.16 m. A robot_radius override can only enlarge the selected profile. Both profiles include a provisional 0.10 m combined engineering allowance; it has not been calibrated. ROS adds planning-grid resolution / sqrt(2) separately. Profiles enclose fixed geometry under yaw rotation; shifted loads, tracking error and continuous motion still need live validation. Unknown cells are blocked by default.

## Interfaces

| Direction | Interface | Type / meaning |
|---|---|---|
| Input | /map | nav_msgs/OccupancyGrid; conservative pooling to at most 2500 planning cells |
| Input | /drive_controller/odom | nav_msgs/Odometry; converted by TF into map |
| Input/output | /goal_pose | Explicit mode consumes a base goal; approach mode publishes the selected base goal |
| Input | /mdp/approach_target | Approach mode only: current map-frame pallet center and entry yaw |
| Output | /mdp/candidate_status | Candidate rejection reasons, selected pose, map revision and solve time |
| Optional output | /mdp/exploration/proposal | ID-bearing observation proposal, map identity, validity and bounded coverage lifecycle; no motion ownership |
| Optional input | /mdp/exploration/event | ID-matched started / arrived / failed; completed steps attest stopped_and_released |
| Output | /mdp/path | nav_msgs/Path; empty when invalidated |
| Output | /mdp/status | std_msgs/String; includes blocked_route and stale/input errors |
| Output | /drive_controller/cmd_vel | geometry_msgs/TwistStamped |
| Output | /mdp/follower_status | docking_ready means arrived and released; control_released alone does not mean arrived |
| Service | /mdp/follower/set_control | std_srvs/SetBool; false releases, true explicitly reacquires |
| Optional bridge | /task/navigation_done | std_msgs/Bool; correlated to a current goal/path/tracking event |
| Optional abort bridge | /mdp/docking_abort_status | Requests docking disable on TIMEOUT/IDLE/DONE; reports unconfirmed if no acknowledgement |
| Optional guard | /mdp/aruco_valid | std_msgs/Bool; marker visibility + fresh TF; not pickup verification |

On arrival the follower requires final position within 0.05 m and yaw within 0.10 rad, sends zero, and confirms stationary odometry for 0.50 s before releasing. It then makes no velocity publications. Map/goal/path changes cannot acquire released control. States outside NAVIGATE/TRANSPORT release it; switching between these navigation stages also releases it. TRANSPORT requires a loaded startup profile; production acquisition requires a current task state and fresh stationary feedback. Docking must be disabled before explicit reacquisition. The optional team_interfaces launch also runs a docking abort bridge; start it before the task manager. It only requests docking disable and reports unconfirmed service outcomes. There is no global speed mux. The optional task bridge requires both goal and path in the same map frame and a current tracking/alignment event. Publish a new current goal after entering each NAVIGATE/TRANSPORT leg; retained goals and zero-distance immediate arrivals are not a mission-ID protocol.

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

The older saved maps have no usable center cells under the current conservative settings. The Nov 13 paired map has 398 unloaded / 364 loaded usable planning cells, but B preplacement and withdrawal endpoints are blocked. Its single world/map pair remains provisional; see the paired-map report. A separate Nov 14 Gazebo/SLAM session now provides local multi-position registration and two successful unloaded navigation legs; its transform is not reusable for the old map or another session. Scene points use world and must be transformed to current map coordinates after verification. The current follower is forward-only and cannot execute a fixed-yaw withdrawal by receiving a rearward goal. Physical docking takeover, loaded transport, placement, three-world mission trials and the 80% complete-transport target remain unaccepted. Historical records are preserved separately from new evidence.
