# Group 17 Forklift

The reference environment is Ubuntu 26.04 ARM64, ROS 2 Lyrical and Gazebo Sim 10.5 Jetty. The simulation baseline comes from Ruijun's Ubuntu backup `Group17_Forklift_Baseline_20261108_221145.tar.gz`. This repository contains the forklift simulation, pallet marker, setup instructions and module interfaces.

## Get the workspace

Accept the repository invitation and use **Code → Download ZIP** to download and extract the source, or clone the repository with Git. Open an Ubuntu terminal in the workspace folder containing `build.sh`.

## Build

Run these commands in Ubuntu with ROS 2 Lyrical installed:

```bash
source /opt/ros/lyrical/setup.bash
bash build.sh
source install/setup.bash
```

For a new ROS installation, install `python3-colcon-common-extensions` and `python3-rosdep`, initialise rosdep if required and resolve the workspace dependencies before building:

```bash
rosdep update --rosdistro lyrical
rosdep install --from-paths src --ignore-src --rosdistro lyrical -r -y
```

Build discovery is scoped to `src/`. Place contributed ROS packages there with distinct package names. Keep generated build files and repair backups out of shared commits.

## Run and check

```bash
ros2 launch group17_forklift sim.launch.py sensors:=true
```

On Ruijun's Parallels Ubuntu setup, use the software-rendering command when graphics acceleration produces a blank or flickering view:

```bash
LIBGL_ALWAYS_SOFTWARE=true QT_QPA_PLATFORM=xcb \
  ros2 launch group17_forklift sim.launch.py sensors:=true
```

In a second Ubuntu terminal, open the same workspace folder and run:

```bash
source /opt/ros/lyrical/setup.bash
source install/setup.bash
ros2 control list_controllers
ros2 run group17_forklift smoke_test.py --sensors --timeout 60
```

The three controllers should be active. The smoke test checks sensor data, clock, joint states and TF. To inspect the marker, use the `rviz:=true` launch option and add an **Image** display for `/camera2/image_raw` with Best Effort reliability. Follow the range and test instructions in [Marker specification](docs/MARKER_SPEC.md). Set `pallet_marker:=false` for the original pallet appearance.

The imported Ubuntu version passed driving, full unloaded lift travel, sensor checks, manual pallet pickup and a loaded turn. The generated model and marker in this shared package have passed static checks. First use in Gazebo needs a camera check with the marker enabled. See [Validation](docs/VALIDATION.md) for the evidence and scope.

- [ROS interfaces](docs/INTERFACES.md)
- [Pallet marker and detection test](docs/MARKER_SPEC.md)
- [Team handoff](docs/TEAM_HANDOFF.md)


## Optional closed-room mapping fixture

The default two-wall scene is preserved. For the four-wall engineering test,
use `closed_room:=true` and follow [the closed-room test procedure](docs/CLOSED_ROOM_TEST.md).
Restart simulation and localisation together and collect a fresh map; previous
world/map alignment and route checks do not transfer automatically.
