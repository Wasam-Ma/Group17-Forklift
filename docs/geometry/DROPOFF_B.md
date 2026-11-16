# Transport destination Point B

Scene definition for the Group 17 MVP. Prepared 11 November 2026 using the generated reference world and the reviewed vehicle/pallet geometry.

## Desired pallet pose

- Identifier: `dropoff_B`.
- Frame: Gazebo `world`.
- Desired pallet XY centre: **X = 0.000 m, Y = -1.000 m**.
- Desired pallet model-origin Z: approximately **0.000 m after settling on the ground**.
- Desired pallet yaw: **0.000 rad**. The 0.60 m pallet dimension is along world X and the 0.80 m dimension is along world Y.
- Fork approach is from the west, with the forklift facing +X; reverse withdrawal is towards -X.

The green visual zone is 1.0 m along X and 1.2 m along Y. Its inner white outline represents the 0.60 × 0.80 m pallet footprint and its arrow points +X. These markings are a visual reference, not a replacement for quantitative position/yaw error measurement or agreed acceptance criteria.

This is the **pallet destination**. It is not the vehicle-base navigation goal. It is also different from the old pre-docking candidate named B.

## Model-based space check

The destination pallet footprint is X = [-0.30, 0.30], Y = [-1.40, -0.60]. The reference world has its front wall at X = 3, side wall at Y = 3 and low box at (2,1). The destination and the nominal placement/withdrawal corridor do not overlap these static scene obstacles.

The current reference-VM manual insertion/lift test measured the carried-pallet origin **0.673913 m ahead of `base_footprint`**, with zero displayed lateral offset and relative yaw. The pallet bottom was approximately 0.080999 m above ground. These measured values supersede the earlier illustrative 0.65 m offset.

| Phase | World base X | World base Y | World yaw | Current map base X | Current map base Y |
|---|---:|---:|---:|---:|---:|
| Pre-placement | -0.973913 | -1.000000 | 0 | -0.973915334 | -0.999372679 |
| Placement | -0.673913 | -1.000000 | 0 | -0.673915334 | -0.999372679 |
| After reverse withdrawal | -1.373913 | -1.000000 | 0 | -1.373915334 | -0.999372679 |

The map snapshot yaw is approximately zero. These are **calculated candidates**, not approved navigation goals. The snapshot at simulation TF stamp 7025.859 s must be refreshed after SLAM corrections, map reloads or a new scene. The physical destination is a current test-scene definition, not a hardcoded destination for every project map.

The measured loaded envelope is X [-0.75,0.973913], Y [-0.40,0.40] in the base frame: 1.723913 m long by 0.800000 m wide. Its enclosing circle centred on `base_footprint` has radius **1.052856368 m before margins**. A 1.03 m radius is insufficient for this loaded projection. This is a single stationary load pose; pallet shift, turning and tracking/localisation errors still need consideration.

At the calculated placement pose, the loaded envelope spans world X [-1.423913,0.30], Y [-1.40,-0.60]. Its planar separations from the front wall, side wall and low box are approximately 2.65 m, 3.55 m and 2.1225 m. A 0.70 m reverse withdrawal would leave an approximately 0.173913 m fork-tip gap behind the deposited pallet entry face. These checks concern the final arrangement and proposed straight withdrawal area; they do not validate the route, turning sweep, load retention or physical placement.

See [the live measurement and handoff](LOADED_GEOMETRY_2026-11-11.md), [measurement JSON](loaded_geometry_measurement_2026-11-11.json) and [independently recomputed values](loaded_geometry_derived_checks_2026-11-11.json). The historical 0.65 m example remains explicitly labelled as superseded in the machine-readable definition.

## Goal conversion and responsibilities

For an actual carried-pallet planar transform `T_base_pallet`, calculate the target vehicle pose as `T_world_base = T_world_pallet_target * inverse(T_base_pallet)`. Then transform that vehicle pose into the current SLAM map frame. This handles load yaw/lateral offset as well as its forward offset.

- **Ruijun:** define this physical destination, provide geometry and validate the common reference setup.
- **Sushma:** map the route, placement approach and withdrawal area; verify the world/map relationship and save the relevant map revision.
- **Keran:** use the measured loaded footprint and transformed base targets to validate route reachability, final heading and control handover.
- **Imi:** agree any final placement correction/verification method and its sensing requirements. The carried pallet's own front marker is not a fixed reference for locating the drop-off area, and Camera 2 has the documented close-range view limitation.
- **Perth:** connect transport, placement, lowering and withdrawal stages, with current-stage completion/failure signals, timeouts and velocity ownership.

## Display the destination in Gazebo

`dropoff_B_zone.sdf` is static and contains visuals only: no collisions, sensors or motion/control plugins. The original pallet stays at its pickup location. Adding the zone does not validate a path through the occupancy map. The visual zone must be spawned again after restarting the simulation unless explicitly included in a later scene revision.

With the reference world already running, from a repository checkout containing this file:

```bash
source /opt/ros/lyrical/setup.bash
ROS_DOMAIN_ID=34 ros2 run ros_gz_sim create \
  -world forklift_world -name dropoff_B_zone \
  -file "$PWD/docs/geometry/dropoff_B_zone.sdf" \
  -x 0 -y -1 -z 0.002 -Y 0
```

The explicit create position flags are required: this tool sends its own pose, and its zero defaults override the pose embedded in the SDF. Verify the green zone at world (0,-1) and its +X arrow in the GUI before using it as a shared scene reference. World-frame destination definition and the current-fixture loaded-offset measurement are supplied; live-map reachability and end-to-end transfer remain outstanding.

## Correct a zone spawned at the default origin

For an existing `dropoff_B_zone`, move only that visual marker to the defined world pose:

```bash
gz service -s /world/forklift_world/set_pose \
  --reqtype gz.msgs.Pose --reptype gz.msgs.Boolean \
  --timeout 5000 \
  --req 'name: "dropoff_B_zone" position { x: 0 y: -1 z: 0.002 } orientation { w: 1 }'
```

A `data: true` reply acknowledges the request. Confirm the actual zone Pose in the GUI afterwards. This does not move the forklift or the pallet.

## Reference VM display confirmation

On 11 November, the operator spawned the visual zone in the running reference world. The initial create command omitted explicit pose flags and placed it at the default origin. After the documented set_pose correction to world (0,-1,0.002), yaw 0, the service returned `data: true` and the operator's screenshot showed the green zone and +X arrow displaced from the stationary forklift. The shared spawn instructions now include explicit position flags.

This confirms the displayed destination marker and intended scene location, not successful transport, placement, numerical localisation accuracy, or a planner-approved vehicle goal.
