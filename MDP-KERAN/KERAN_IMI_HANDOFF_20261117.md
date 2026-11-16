# Keran navigation / Imi handover — 2026-11-17

This update changes only Keran's navigation package, configuration, tests and documentation. Teammates' source files are unchanged, and neither Gazebo nor the forklift was run. The published baseline is `mdp@e7a548e`; these updates are published on the `mdp` branch; see `GITHUB_MDP_INTERFACES_20261117.md`. No interface is assumed for the unpublished task manager v7.

The two unloaded Gazebo runs recorded on November 14 apply to the code used at that time. This update has completed source and installed-package regression tests, launch checks with motion disabled, and map-file checks. Joint Gazebo testing and loaded-operation acceptance of the updated code remain pending.

## Navigation changes in this update

- The Follower and Task Bridge both support `NAVIGATE` / `TRANSPORT`. A stage change clears the completion flag and releases control, including transitions between the two navigation stages. Each new stage requires a new goal/path and an explicit control request.
- `TRANSPORT` requires navigation to have started with the loaded footprint profile. The production launch supplies matching configuration to the Planner and Follower, leaves control disabled by default, and requires the current task state plus fresh odometry showing a sustained stop. Defaults are 0.50 s, linear speed ≤0.02 m/s and angular speed ≤0.03 rad/s. Replayed, stale, missing or moving feedback cannot satisfy this check.
- The footprint profile, radius, `goal_mode` and docking-filter settings are startup parameters. Changes while running are rejected so that reported parameter values cannot diverge from the cached planner envelope. Use the stopped restart procedure below when switching to loaded navigation.
- Candidate filtering now includes Imi's current nominal interface limits: the entry is 0.95–1.842 m ahead of the base, the target fork-tip gap is 0.20 m, maximum alignment travel is 0.35 m, and the reserve is 0.05 m. Candidates exceeding the alignment-travel budget, such as a 0.60 m gap, are rejected. Actual camera visibility still requires joint validation.
- The new `scene_goals` tool binds its output to the supplied map capture and pose pairs from the same session. It produces two vehicle-base goals and map-route checks. It requires at least two physical positions with a baseline ≥0.20 m, positive and increasing synchronized timestamps, and a matching map digest. The final pose pair must be within 5 s of the map capture. The old Candidate A/B poses must not be reintroduced as handover goals.
- The loaded envelope is recalculated from the supplied pallet pose relative to the base, retaining an engineering allowance and rounding the required radius up to the next centimetre. The 1.16 m minimum applies only to its corresponding geometry; changes in offset or rotation may require a larger radius. The B pre-placement goal is derived from the same supplied offset.

Source location: `src/mdp_keran/` in the desktop project, and `MDP-KERAN/src/mdp_keran/` on the published `mdp` branch. The integration branches use `src/mdp_keran/` at the repository root. See the publication note for explicit build commands. Transfer only the navigation package and interface documentation; exclude the old reference repository, build caches and large delivery ZIP files.

## Interfaces for Imi

| Interface | Type | Contract |
|---|---|---|
| `/goal_pose` | PoseStamped | Vehicle-base goal and final heading in the current map frame |
| `/mdp/follower_status` | String | `docking_ready` for the current leg means position/heading tolerances are met, a stop has been observed, and navigation has released control |
| `/mdp/follower/set_control` | SetBool | `false` releases control; `true` explicitly requests it. Production operation requires the current task state and stationary feedback. A new path does not acquire control automatically |
| `/task/navigation_done` | Bool | The Bridge associates completion with the current stage, goal, path and tracking event; success is not inherited from the previous leg |
| `/mdp/planning_context` | String JSON | Planner instance ID, profile, actual radius, map SHA256/revision/stamp/frame and `route_ready`; this does not authorize motion |
| `/drive_controller/cmd_vel` | TwistStamped | Navigation publishes while it owns control and becomes silent after release, allowing docking control to take over |

The Bridge retains the compatible Bool interface; it does not implement a complete mission-ID protocol. The task coordinator must serialize goals and handovers for each leg. Starting another leg within the same task state still requires resending the goal. A failure requires control release and an explicit reset.

Imi's existing interfaces are `/docking/set_enabled` (SetBool), `/docking/status` (JSON containing `run_id` and `state`), and `/task/docking_done` / `/task/insertion_ok` (Bool). A successful enable-service response means the request was accepted. Continue observing the current run for `ALIGN → INSERT → DONE` or failure. The docking node calls the navigation release service and waits for its response.

## Restarting loaded navigation after stopping

1. After pickup has been verified using actual visual evidence, record the current carried-pallet pose `(x,y,yaw)` and its source. Do not automatically reuse the historical 0.673913 m offset.
2. Set `/docking/set_enabled=false` and confirm docking is disabled, then set `/mdp/follower/set_control=false`. Confirm a sustained stop from odometry; a service response alone does not establish a physical stop.
3. Stop only the old navigation launch, preserving the same simulator, SLAM session and ROS Domain. Ensure there is no second Planner/Follower instance.
4. Start `ros2 launch mdp_keran navigation.launch.py footprint_profile:=loaded goal_mode:=explicit enabled:=false robot_radius:=R`, with `R` at least the tool's `required_robot_radius_m`. Do not substitute parameter changes while running for this restart.
5. Republish the current `TRANSPORT` state. Check the loaded profile, radius and map digest in `planning_context`. The new instance must first accumulate enough fresh stationary feedback.
6. Supply the B **vehicle-base pre-placement** goal in the current map frame, inspect the new path, then explicitly request `set_control=true`.
7. On arrival, stop and release navigation. Final placement, fork lowering and straight reverse fork withdrawal at a fixed heading belong to subsequent actions; reverse point tracking by this Follower cannot substitute for those actions.

When the Bridge is needed, run only one instance of `ros2 launch mdp_keran team_interfaces.launch.py`. The combined integration launch does not start it automatically. If a future task manager supplies its own bridge, avoid running a duplicate.

## Goal tool for the current map

Installed entry point: `ros2 run mdp_keran scene_goals --help`. The tool does not publish goals or call control services.

Point B and the pickup pallet are read from the same `scene_waypoints.json` by default. Use `--scene-registry` to specify a confirmed scene definition, and `--pickup-pallet-world` to supply the actual pickup-pallet pose.

Map JSON fields are `frame_id, stamp_ns, width, height, resolution, origin:[x,y,yaw], data`. First calculate its digest with `--map capture.json --map-sha256`. Registration JSON supplies `session_id`, a matching `source_map_sha256`, and `frame_pairs`. Each pair contains the same `session_id`, planar world/map poses `(x,y,yaw)`, and `world_stamp_ns` / `map_stamp_ns`. These inputs must come from actual captures at at least two positions. Do not reuse them after restarting the simulation or SLAM.

```bash
ros2 run mdp_keran scene_goals \
  --map capture.json --registration registration.json --session-id ACTUAL_SESSION_ID \
  --preapproach-world X Y YAW --pickup-pallet-world PX PY PYAW \
  --carried-in-base DX DY DYAW --carried-source measured_current_session \
  --output goal_packet.json
```

Replace the uppercase placeholders with actual inputs from the current session. Output includes `goals.pickup_preapproach.pose_map`, `goals.B_preplacement.pose_map`, map routes, nominal docking compatibility and the required radius. `measured_current_session` is a source declaration made by the caller; it does not automatically certify measurement accuracy.

Matching capture digests establish internal consistency of the supplied files. Before use, compare them with the current `planning_context` and check actual low obstacles, load retention and the route. A high-mounted LiDAR map cannot establish three-dimensional contact clearance. Output always retains `authorizes_motion=false`; joint pre-docking approval and actual loaded-operation validation remain false.

## Items to confirm jointly with Imi

1. Agree on the same integration commit and controller configuration, using the detector that provides entry/base/fork poses.
2. Check the new candidate near world `(0,0,0)`, yaw 0, with a 0.35 m fork-tip gap: can Camera 2 see the complete, fresh marker? Do the actual capture/travel limits still match the configuration above?
3. Validate navigation stopping and releasing control, explicit docking activation, the current `run_id` progressing through ALIGN/INSERT/DONE, and stop/retry behaviour after marker loss, cancellation or failure. Check mutual exclusion of actual velocity output, rather than relying on the number of ROS publisher objects.
4. Supply the carried-pallet pose after a verified pickup, its offset uncertainty and evidence of load retention. Use these to check the loaded envelope and the B vehicle-base goal.

Complete arrival → release → Imi takeover first, then test the loaded route to B after pickup has been verified. The old Candidate A/B poses remain unaccepted. The 35 cm candidate is also pending Imi's approval. A short English message is provided in `IMI_MESSAGE_20261117.md`.

## Validation results for this update

- Full source regression: 219 passed.
- Installed navigation-package regression: 190 passed; hashes of 33 installed module/launch/configuration files match the source.
- Unloaded and loaded launch checks passed with control disabled. Planner/Follower profiles match, task state is required, and a loaded-radius override of 1.03 m is rejected.
- The new MDP map-goal tool passed both map-route diagnostics using the historical November 14 capture. Inputs and results are explicitly marked as historical, conditional checks; they do not validate current vehicle motion or loaded operation.
- The first installed-package test attempt set only `PYTHONPATH` without sourcing the installed overlay, so ament could not locate the package. The failure log is retained. After sourcing the correct overlay as documented, all 190 tests passed. Product checks were not relaxed to obtain this result.

Evidence: `evidence/keran_interfaces_20261117/final_summary.json`. The updates described in the English message are published on `mdp`. When sending it to Imi, specify the exact published commit or attach the matching navigation package. Joint testing must have only one task-state coordinator; do not run the task manager while manually overriding its state.
