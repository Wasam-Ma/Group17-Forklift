# Fixture qualification results

**All three final worlds passed geometry, current navigation-core compatibility and actual stationary Gazebo loading.**

| World | Interior obstacles | Loaded preview length | Buffer beyond 1.23 m | MDP/A* core | Actual Gazebo stationary |
|---|---:|---:|---:|---|---|
| 01_open | 0 | 7.47 m | 0.768 m | 6/6 pass | pass |
| 02_static_obstacles | 3 | 9.02 m | 0.118 m | 6/6 pass | pass |
| 03_cluttered | 11 | 8.46 m | 0.108 m | 6/6 pass | pass |

The preview uses a conservative all-heading disk and an extra 0.10 m route reserve. It is not the measured physical path of a loaded vehicle.

Checks:

- 3 SDF files pass `gz sdf -k`.
- 9 geometric legs pass: empty-to-candidate, conditional loaded-to-B and conditional post-withdrawal parking in each world.
- 18 checks pass with the existing Keran MDP/A* cores, conservative pooling at <=2,500 cells, unknown blocking and unchanged radii/settings.
- 3 actual Jazzy/Harmonic simulations loaded the real unchanged robot/pallet, active drive/lift/joint-state controllers, scan, odometry, joints and both rendered cameras.
- 6 SDF marker-pattern checks decode IDs 17 and 23. Actual docking-range camera detection is not claimed.
- Stationary simulator checks sent zero motion commands and left no owned processes running.

No full transfer trials have been run. Navigation arrival, current-load retention, docking takeover, placement, withdrawal, parking execution and success-rate targets are not accepted by these fixture checks.

Draft failures in `validation/design_v1/` and `design_v2/` are historical and excluded from final acceptance. They motivated larger coarse-grid corridors; body dimensions, MDP rewards/probabilities, unknown policy and safety inflation were not weakened.

The first draft failed conservative coarse-grid connectivity. A second draft was geometrically reachable but exposed an MDP policy cycle. The final layout has space for both cores while retaining an eastern loaded detour and eleven clutter obstacles.

Headless Gazebo required ROS launch to escalate shutdown from SIGINT to SIGTERM after its 5 s grace period in the local VM. The owned children were then checked closed; this is recorded in launch logs.

Full file provenance and final world hashes are in `validation/summary.json`, `config/provenance.json` and `SHA256SUMS.txt`.
