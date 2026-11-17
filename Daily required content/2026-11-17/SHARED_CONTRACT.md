# Shared integration contract
Read [root README](../../README.md), [integration status](../../docs/INTEGRATION_STATUS.md), [interfaces](../../docs/INTERFACES.md), [docking R3](../../docs/DOCKING_R3.md), [lift completion](../../docs/LIFT_COMPLETION.md).

## Common fixture
Use closed_room:=true and the same generated world, robot and obstacles for a joint test. Record actual world settings and commit. Historical reference pallet origin is world (1.55,0,0), yaw 0; verify it matches the current fixture. World coordinates are not map coordinates.

Pre-docking reference: world base approximately (0,0,0), yaw 0, about 0.35 m fork-tip clearance in the reference geometry. This is a candidate, not joint navigation/docking approval. Older A/B candidates must not be treated as approved. 0.25 m is the visual-to-odometry handover gap, not a universal navigation stopping distance.

Placement B reference: pallet target world (0,-1), yaw 0 in [B documentation](../../docs/geometry/DROPOFF_B.md). This is provisional for today's joint test, not an approved loaded route. A green visual zone is not an ArUco destination marker. Refresh map correspondence after SLAM changes. Distinguish pallet target, preplacement base, placement base and withdrawal base.

## Interfaces and ownership
- SLAM: /map and map -> odom; drive odometry: odom -> base_footprint. One authority per transform.
- Docking odometry: /localisation/odometry/filtered and /localisation/fusion_status; private docking_odom does not replace navigation TF.
- Camera 2: /camera2/image_raw and /camera2/camera_info; marker ID 17, black marker side 0.10 m.
- Navigation releases /mdp/follower/set_control (SetBool false), confirms stationary arrival/final heading, then docking activation uses /docking/set_enabled. Bind feedback to the current operation; stale Bool values do not prove a new arrival.
- /docking/status DONE + inserted true means insertion completed. After the lift command and fresh joint feedback at target, /task/lifted and /lift/status report LIFTED. No full marker is needed after valid insertion handover. /task/pickup_ok is no longer the default gate.
- LIFTED is action completion, not independent pallet-retention verification. No additional sensor is required. Confirm actual pallet handling visually during joint tests.
- Unknown map cells remain unknown/blocked for accepted navigation. Roof LiDAR does not certify low obstacles.

## Current evidence
R3 insertion and subsequent manual 0.10 m lift succeeded on the user's Lyrical/Jetty setup. New LIFTED reporting has offline regression coverage but no live acceptance yet. Full autonomous A-to-B transfer remains unaccepted. Jazzy/Harmonic runtime is not certified by the Mac-side checks.
