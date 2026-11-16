# Group 17 Forklift — SLAM Map Handover

## Map files
- Occupancy map: forklift_map_expanded.pgm
- Metadata: forklift_map_expanded.yaml
- Resolution: 0.05 m/cell
- Origin: (-2.980, -2.965, 0 rad)
- Frame: map
- Unknown cells preserved from SLAM output.

## Coordinates
- Forklift start: (0.0, 0.0, 0 rad), nominal world pose
- Current Gazebo forklift pose: (-0.083572, 0.0, 0 rad)
- Pallet centre: (1.55, 0.0, 0 rad), Gazebo world
- Candidate pre-docking pose: (0.40, 0.0, 0 rad)
- Pallet destination Point B: (0.0, -1.0, 0 rad), Gazebo world

## Coordinate alignment
At the checked forklift pose:
- Gazebo world X: -0.083572 m
- SLAM map X: approximately -0.094 m
- Difference: approximately 0.0104 m

Map/world alignment is supported at this pose but is not
independently validated throughout the environment.

## Approach
- Candidate fork-entry direction: from -X toward +X.
- Pre-docking pose is provisional, not a confirmed navigation goal.
- Point B is the pallet destination, not the forklift navigation goal.

## Mapping results
- Start-to-pallet: connected through known-free cells.
- Start-to-Point B: connected through known-free cells.
- Pallet-to-Point B: connected through known-free cells.
- Preliminary pre-docking map coverage checked.
- Unknown cells remain around pallet and Point B.

## Pending validation
- Confirm exact fork-entry direction with geometry owner.
- Verify complete forklift and carried-pallet footprint clearance.
- Validate turning, pickup, placement and reverse withdrawal.
- Confirm reachable pre-docking and placement poses with Keran.
- Check whether low obstacles absent from LiDAR map need
  additional representation in the planner.
