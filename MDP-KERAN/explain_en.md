The new ROS package is located in `src/mdp_keran`, and the old pure Python validation version is retained in `offline`.

New additions: ROS map/pose/goal inputs, coordinate transformations, Path output, `blocked_route` state, replanning on map updates, independent waypoint tracking node, timeout and failure stopping, launch files, parameter files, automatic testing for three scenarios, and demonstration commands adapted for the team's forklift.

Please read `README.md` and `HANDOFF_STATUS.md` first (tested / unfinished / specific blockers). You can also reference the file named "交付说明.md".

Shortest execution flow:

```bash
cd ~/Desktop/MDP-KERAN
source /opt/ros/jazzy/setup.bash
colcon build --base-paths src
source install/setup.bash
export ROS_DOMAIN_ID=31
ros2 launch mdp_keran demo.launch.py scenario:=open
```

After exiting, change `open` to `detour` to run obstacle bypassing, or change it to `unreachable` to view path blockage. This demo uses a synthetic map and a kinematic test vehicle; do not run it in the same ROS domain as the Gazebo forklift at the same time.

`evidence/ros_validation.png` demonstrates three cases: normal, detour, and failure; `evidence/gazebo_tracking.png` shows the short-distance closed-loop tracking results of the actual Gazebo forklift. Also included are terminal logs, sensor checks, lifting results, and raw trajectories. No video was recorded; images and actual terminal outputs are used as demonstration materials this time.

Gazebo completed an unloaded 0.10-meter lift and short-distance tracking; complete autonomous transport, SLAM mapping, and loaded obstacle avoidance have not been completed.