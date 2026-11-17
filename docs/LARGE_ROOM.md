# 10 x 10 m mission fixture — 17 November

New opt-in scene; the old small docking test remains available. Run `ros2 launch group17_forklift large_room.launch.py` after rebuilding and sourcing this branch. Apply the same working graphics and DDS environment used for the small scene. Alternatively pass `large_room:=true` to integration.launch.py.

All coordinates below are **world**, metres/radians, not SLAM map coordinates:

| Reference | x | y | yaw |
| --- | --- | --- | --- |
| Robot base start / pre-docking candidate | -3 | -3 | 0 |
| Pickup pallet origin | -1.45 | -3 | 0 |
| B pallet target | 3 | 3 | 0 |

Walls have inner faces at +/-5 m (10 m clear interior), thickness 0.10 m and height 2.2 m. The two corner regions are inset by 2 m to leave turning/withdrawal space. Robot-to-B straight distance is approximately 8.49 m; pallet-A-to-B straight distance is approximately 7.47 m. Actual route length depends on planning. Pickup relative geometry remains the same as the small fixture. Existing low_box remains at (2,1), size 0.3 x 0.3 x 0.3 m; this scene is not an obstacle-free benchmark.

B is a visual-only green pallet-sized target with no collision and no ArUco marker. No target is automatically sent to navigation. Base placement goals must be derived from actual loaded pallet offset and validated; do not send the pallet centre as the vehicle goal.

## Required handovers
- Sushma: build a fresh map for this fixture; previous maps and world/map pairs do not apply. Record current pose pairs and scene/commit.
- Keran: validate navigation/loaded routes and convert goals into the current map frame. Wheel odometry can start near zero despite a world spawn at (-3,-3); do not equate odom, world and map.
- Imi: reuse relative visual alignment and bounded insertion. Validate the translated start and agree B placement control with Ruijun.
- Ruijun: keep the existing successful small-scene evidence; this new scene has XML/geometry checks only until live tested. B target and pre-docking candidate remain unaccepted for live navigation.

Reference parameters: [large_room.json](../src/group17_forklift/config/large_room.json).
