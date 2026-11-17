# Forklift SLAM Mapping Handover — 17 November 2026

## Scene
- Environment: large_room, Gazebo Harmonic / ROS 2 Jazzy
- Scene commit: 958d089a78892469ddd271d4535f48496ecccbf7
- Room: 10 m x 10 m clear interior
- Pallet A: world (-1.45, -3.00), yaw 0
- Destination Point B: world (3.00, 3.00), yaw 0
- Low obstacle: world (2.00, 1.00), 0.30 m cube
- Point B is a pallet destination, not a forklift base goal.

## Saved Map
- Image: forklift_large_room_latest.pgm
- Metadata: forklift_large_room_latest.yaml
- Resolution: 0.05 m/cell
- Origin: (-2.107, -2.197, 0)
- Dimensions: 205 x 206 pixels
- Observed cells: 86.22%
- Unknown cells: 13.78%
- Unknown cells have not been manually changed to free.

## Stationary Localisation Observations
World and map measurements were collected sequentially, not simultaneously.

Position 1:
- World: (-2.999240, -2.786220), yaw 1.525530 rad
- Map: (-0.048, 0.243), yaw approximately 1.505 rad

Position 2:
- World: (-2.995120, -2.695220), yaw 1.525530 rad
- Map: (-0.043, 0.334), yaw approximately 1.502 rad

- Approximate movement between observations: 0.091 m
- World/map alignment is provisional.
- Do not reuse this alignment in another SLAM session.

## Provisional Candidate Goals
- Pallet pre-docking candidate: world (-3.00, -3.00, 0)
- This is a geometric suggestion only, not an approved navigation goal.
- Keran must validate map-frame conversion, footprint clearance and reachability.
- Imi must validate final docking geometry.
- Point B vehicle placement and reverse-withdrawal goals remain to be agreed.

## Coverage and Safety Limitations
- Approximately 39% of a sampled 1 m x 1 m region around the estimated Point B location remains unknown.
- The Point B centre was estimated using two nearby localisation observations; this is not a validated full-room registration.
- Loaded transport, placement and reverse withdrawal have not been demonstrated.
- The roof-mounted LiDAR may miss the low obstacle at world (2, 1).
- Treat unknown occupancy cells as blocked for conservative planning.
- Full forklift and loaded-pallet clearance must be checked before navigation.

## Required Follow-up
1. Keran: assess map-frame registration, candidate poses and route clearance.
2. Extend SLAM coverage around Point B and the withdrawal region.
3. Verify the low obstacle against Gazebo collision geometry.
4. Coordinate with Imi on docking, placement and withdrawal goals.
5. Complete loaded-route validation before claiming mission readiness.
