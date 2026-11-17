# Keran mdp publication — 18 November 2026

Code/evidence commit: [`ce0cc73`](https://github.com/Wasam-Ma/Group17-Forklift/commit/ce0cc7396d72cba1671ec3994f9811c7e0e6120b), based on `b08de5a`. Target branch: [`mdp`](https://github.com/Wasam-Ma/Group17-Forklift/tree/mdp/MDP-KERAN). Only the `MDP-KERAN/` subtree changes; no teammate branch, root-level integration package or `main` merge is included.

## Delivered files

- `MDP-KERAN/src/mdp_keran/`: transport-request adapter, lease-protected loaded follower, exact placement-base geometry, explicit per-run cargo confirmation, new read-only registration collector and tests.
- `MDP-KERAN/WORLD_MAP_REGISTRATION_20261118.md`: real local Gazebo registration result, limits and live collection procedure.
- `MDP-KERAN/TRANSPORT_B_HANDOFF_20261118.md`: request/confirmation/control/arrival contract and launch commands.
- `MDP-KERAN/IMI_TRANSPORT_MESSAGE_20261118.md`: English draft for Imi; not automatically sent.
- `MDP-KERAN/evidence/world_map_registration_20261118/`: actual new-session captures, synchronized pairs, stopped teardown, conditional B review and final test/audit logs.
- `MDP-KERAN/evidence/large_room_transport_20261118/`: original saved-map review and numerical ROS transport-interface tests.
- `MDP-KERAN/maps/large_room_20261117/`: unchanged read-only copy of Sushma's published map and original handover/checksums.

## Build and integration

On this branch, build from the repository root:

```bash
source /opt/ros/jazzy/setup.bash
colcon build --base-paths MDP-KERAN/src --packages-select mdp_keran
source install/setup.bash
ros2 run mdp_keran record_registration --help
```

For an integration workspace, copy only `MDP-KERAN/src/mdp_keran/` as its one `src/mdp_keran` package and build/source it. Preserve the teammates' scene/localisation/task packages. Do not run a second Follower or coordinator. Registration uses the simulator's ROS domain and GZ partition; the read-only tool never moves the vehicle. The full simulator reproduction additionally requires the pinned `group17_forklift` and `group17_localisation` packages described in the registration guide.

## Verified scope

- **261 source tests**, **232 installed-package tests**; **41 installed files** match. Desktop `local_integration` installation also matches.
- Actual empty-fork Jazzy/Harmonic registration: three stopped positions, 0.574 m baseline, exact timestamps, maximum 7.6 mm local sample residual. No teleporting. The assisted mapping flag is simulator-only; production unknown blocking is unchanged.
- The new session is archived and closed. It does not certify the old saved map or a restarted scene, and does not establish full-room accuracy.
- Peer load reference gives vehicle world goal `(2.248549775,3.002000314,0.002721)` and radius **1.23 m**. It remains unsynchronized historical reference.
- B still intersects **530 unknown cells** in the registered test map; the loaded preview returns `invalid_goal`. No loaded Gazebo navigation, placement, withdrawal or parking acceptance is claimed.

Next live integration needs observed B/corridor coverage, current-session registration, simultaneous stamped payload geometry after lift and actual cargo confirmation for that run. Arrival means stopped and navigation released. Placement/lowering/withdrawal remain the external owner's stage; parking is disabled.
