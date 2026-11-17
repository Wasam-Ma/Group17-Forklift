# Keran — planning, following and navigation handover
## Required files
- [Active planner/follower package](../../src/mdp_keran/)
- [Navigation handover references](../../MDP-KERAN/DOCKING_HANDOFF.md)
- [Geometry](../../docs/geometry/geometry_report.json)
- [Measured loaded geometry](../../docs/geometry/loaded_geometry_measurement_2026-11-11.json)
- [B reference](../../docs/geometry/DROPOFF_B.md)
- Sushma's map/YAML, revision and pose-pair evidence; request current files if only historical data is available.

## Today
Validate a reachable pre-docking base pose and heading using current footprint/inflation and the exact map revision. Coordinate acceptable clearance and capture limits with Imi. Confirm stationary arrival, release velocity ownership and hand over the current goal result. Prepare loaded navigation to B using the loaded footprint.

## Wednesday
Complete loaded route/placement approach and withdrawal route checks; test blocked goals and online replanning; expose MDP/A* selection with identical maps, goals and follower. Record planning times and parameters.

You can develop/test planning, control release, A* and failure handling before the final map is ready. Final live route acceptance requires Sushma's matching map and Imi's accepted docking start. Do not shrink the safety radius merely to admit an unsafe goal.
