# MDP waypoint and Gazebo update — 2026-11-14

This publication updates only `MDP-KERAN/` on `mdp`, based on `4a7c51f648725114afd44b2edc644c22dbf6ea6d`, following Keran's instruction to resolve coordinate ambiguity, test locally where possible and upload the fixes. Team source packages and main are unchanged.

Scene/business points now use Gazebo world; navigation uses a checked transform into the current map session. Historical Candidate A/B retain their IDs and remain unaccepted ordinary navigation stops. The Point B pallet destination is distinct from the derived vehicle goal. Missing current-session registration prevents the legacy checker from reporting world-labelled candidates as map goals.

The actual team closed-room Gazebo fixture, ros2_control and fresh SLAM ran in a private local Jazzy/Harmonic session. A selected safe preapproach and the Point B vehicle preplacement both passed unloaded navigation, final pose, observed stationary stop, release and post-release command silence. World errors were 0.68 cm / 0.0296 rad and 4.18 cm / 0.00145 rad respectively. Targets came from same-session simulator pallet ground truth and canonical B/historical carried offset; this does not validate autonomous perception or cargo handling.

Actual runs exposed and fixed TF numeric serialization and final-orientation position oscillation. Position capture uses an inner 2.5 cm radius while final acceptance remains within 5 cm. Production launch/config now starts disabled. Complete source regressions: 193 passed; installed checks: 81 passed; installed module/config/launch matches: 31. Final evidence binds all 19 current module hashes.

Read `WAYPOINT_READINESS_20261114.md` and `evidence/gazebo_waypoint_20261114/final_summary.json`. Failed development captures remain available. Bounded assisted mapping is recorded separately from autonomous exploration. The old paired map and its unknown cells were not edited; new live coverage belongs to a different map session. Loaded turning/transport, pickup/takeover, placement, reverse withdrawal, latest vision/task integration and three-world mission trials remain unaccepted.

The latest vision source at `44b3276a` is included only as a read-only reference. Its changed command/message API still needs integration; it was not run as part of the unloaded navigation acceptance. No teammate source file was modified.

The frozen desktop ZIP contains 918 reviewed payload files, excluding worktrees/build/install caches. Its internal manifest binds the payload. The root publication manifest also records the ZIP digest; `SHA256SUMS` covers publication metadata and the ZIP. Earlier upload notes describe earlier phases.
