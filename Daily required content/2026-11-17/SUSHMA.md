# Sushma — mapping and localisation
## Required files
- [Localisation source/config/launch](../../src/group17_localisation/)
- [Historical maps](../../maps/) and [mapping handover evidence](../../mapping_handover/)
- [Geometry](../../docs/geometry/README.md), [loaded geometry](../../docs/geometry/LOADED_GEOMETRY_2026-11-11.md)
- SHARED_CONTRACT.md for common fixture and candidate goals.

## Inputs
Ruijun's working simulation must provide /clock, /scan, /imu, /drive_controller/odom and robot TF. These interfaces already exist. Ask for the exact fixture/commit, not a completed mission.

## Today -> Keran
Provide expanded map image + YAML, revision/hash, scene/commit, resolution/origin, candidate base poses labelled map/world and timestamped stationary world/map pose pairs from at least two positions. Identify uncovered route/withdrawal areas and low obstacles. Candidate goals require Keran's clearance/route check and Imi's docking check; you need not approve them alone.

## Wednesday
Resolve localisation/TF issues, deliver repeatable map startup/save commands, support loaded route and withdrawal tests. Do not wait for planning or docking completion to continue mapping. Never paint unknown cells free.
