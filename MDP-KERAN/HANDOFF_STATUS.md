# First runnable handoff — 2026-11-09

## Running / demonstrated

- ROS 2 planner and follower run as separate nodes. `/map` and odometry produce `/mdp/path`; the follower publishes the forklift's `TwistStamped` velocity interface.
- Open map: actual ROS nodes and synthetic kinematic robot reached the goal.
- Obstacle detour: actual ROS nodes and synthetic kinematic robot followed a route around the obstacle and reached the goal.
- Unreachable goal: `blocked_route`, empty path, zero velocity commands.
- Gazebo forklift: all three controllers active; all 21 team smoke-test checks passed, including clock, odometry, joint feedback, IMU, LiDAR and both cameras.
- An unloaded lift command reached 0.10 m according to joint feedback.
- Live Gazebo short tracking: MDP + the new follower commanded the actual forklift. Goal odom x=0.20 m, final odom x=0.170226 m and y≈0, inside the configured 0.03 m position tolerance. Evidence uses actual forklift odometry, not synthetic feedback. Ground-truth displacement was not separately checked.

The Gazebo test uses an artificial local occupancy map with a pallet proxy, not SLAM. It is a short straight tracking check near spawn, not a full-world navigation or transfer demonstration. The graphics process may close when the tool session ends; use README commands to restart it.

## Tested

| Test | Result | Evidence |
|---|---|---|
| ROS package build on Jazzy | Passed | `evidence/build.log` |
| Original MDP/A* numerical and boundary tests | 29 passed | `evidence/unit_tests.txt` |
| Tracking limits/goal stop and nonidentity TF conversion | 4 passed | `evidence/tracking_tests.txt` |
| Open / detour / unreachable end-to-end ROS | Passed | `terminal_recording.txt`, `ros_results.json`, `ros_validation.png` |
| Stale odometry / empty path / missing TF stopping | Passed | `ros_safety.txt` |
| Gazebo controller activation | 3 active | `gazebo_controllers.txt` |
| Team data-flow smoke test | 21 passed | `gazebo_smoke.txt` |
| Unloaded lift 0.10 m | Reached target | `gazebo_lift.txt` |
| Actual Gazebo MDP + follower | Short straight route reached tolerance | `gazebo_tracking.txt`, `.json`, `.png` |

Paths in the table are relative to `evidence/` unless already prefixed. Terminal logs are real captured output. The deliverable includes pictures rather than a video; no fabricated motion video is provided. Raw launch logs may contain expected shutdown messages and graphics warnings; pass/fail is based on the explicit assertions and feedback records, not absence of log warnings.

## Unfinished

- SLAM and localization package integration; the team baseline does not publish `/map` or `map -> odom`.
- Full Gazebo open/detour/unreachable suite with maps matching world geometry; these three full scenarios are currently validated using the ROS kinematic fixture.
- Dynamic obstacle handling, laser-based immediate collision avoidance, continuous swept-footprint checking.
- Final goal orientation, precise pallet docking, pickup, loaded driving and placement.
- A complete task manager consuming `blocked_route` and deciding retry/abort.
- Large-map downsampling/local-window planning, incremental/warm-start optimization and performance tuning.
- Covariance/TF-age gating, action arbitration between docking/navigation/manual control, controller acceleration shaping.
- Verification on the original ROS Lyrical / Gazebo Jetty reference machine.

## Specific blockers and decisions needed

1. Actual navigation input:provide the agreed SLAM `/map` and localization TF owner for `map -> odom`. Missing TF causes an explicit stop rather than assuming coordinate frames match.
2. Footprint:confirm unloaded/loaded vehicle envelope and safety margin. Production radius 0.9 m is provisional; synthetic demonstrations use 0.2 m and must not be used as the real forklift's radius.
3. Version difference:Jazzy could not import `launch.actions.LogError`; the isolated compatibility copy replaces that log action with `LogInfo` and generates SDF 1.9 instead of 1.12. The actual shutdown behaviour remains. These changes are not pushed to the team repository.
4. Communication environment: ROS shared-memory communication failed across isolated execution contexts. A UDP-only Fast DDS profile restored data flow and is included, with exact environment settings in README.
5. Map size:grids above 2500 cells are rejected explicitly, pending a conservative downsampling/local planning implementation. Do not present this initial Python implementation as real-time large-map navigation.

No remaining blocker prevents the standalone handoff demos from running on this tested VM. Items 1–2 block claiming readiness for arbitrary real-world/loaded navigation.
