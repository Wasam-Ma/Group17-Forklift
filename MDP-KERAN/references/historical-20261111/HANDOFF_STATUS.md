Latest local ArUco/task-manager integration (78 tests): [TEAM_ARUCO_INTEGRATION.md](TEAM_ARUCO_INTEGRATION.md). This local update has not been pushed to GitHub.

Candidate-map update (2026-11-11): PRE_DOCKING_REVIEW.md records exact upstream map copies and preliminary A/B checks; neither candidate is approved.

# Current local handoff — 2026-11-10

See DOCKING_HANDOFF.md for the control contract and exact commands. No GitHub changes were submitted in this update.

## Implemented and tested

- W6: /map + robot odometry input, TF conversion, nav_msgs/Path output, conservative downsampling and a rotate-and-track follower.
- Exact requested final goal position is appended after grid-center planning; follower aligns final yaw (0.10 rad default).
- Natural arrival: one final zero command, docking_ready, then no velocity publications. Explicit SetBool release/acquisition is available. New maps/goals, input loss and shutdown cannot restart a released follower.
- 60 offline/ROS callback/tracking/ownership tests passed.
- Synthetic ROS handoff route in map frame, nonidentity map→odom TF: test goal (3.125,-0.375,pi/2), position error 0.0777 m, yaw error 0.0979 rad. Docking stub published 107 commands; follower published zero during docking. The test counted zero and nonzero publications.
- Actual Gazebo forklift, artificial local occupancy map: short odom goal (-0.2,0,0), final odometry (-0.17163,-0.00135); no further follower publications during the two-second post-release observation. This is an unloaded test near spawn, not the agreed pallet route.
- Stale pose, empty path and missing TF stop checks passed after the change.
- Previous stationary SLAM/EKF/map/TF integration and saved-map auditing are recorded in LOCAL_INTEGRATION.md. Enabled=false is now silent; earlier zero-command counts are historical.

## Pending / blocked

- Team pre-docking route acceptance: no agreed map revision, pallet approach pose and pre-docking x/y/yaw yet. Synthetic and short Gazebo targets are explicitly labelled test targets.
- Current saved maps have no traversable centers under unknown-blocked + provisional conservative footprint settings. More coverage and full footprint calibration are needed.
- Loaded geometry, precise marker docking, pickup/placement, global task manager and multi-controller command mux remain outside this module.
- Full Gazebo obstacle-detour/unreachable scenarios on world-matching maps, dynamic avoidance, TF-age/covariance gating and real-time performance remain unverified.
- Teammate code compatibility changes exist only in the local copied model, not the team repository.

## Evidence

- evidence/docking_handoff/result.json, handoff.png, terminal.log: route and ownership test.
- evidence/gazebo_tracking.json, gazebo_tracking.png and docking_handoff/gazebo-terminal.log: actual forklift short tracking/release.
- evidence/docking_handoff/unit_tests.log, build.log, safety.log: tests/build/watchdogs.
- evidence/ros_results.json, ros_validation.png: synthetic normal/detour/unreachable regression.

Pictures and terminal logs are provided; no video was recorded. Raw Gazebo logs can include graphics/log-directory or shutdown warnings; inspect the explicit assertions and stated test limits.
