# Group 17 Forklift | Week 7 shared workspace

The reference environment is Ubuntu 26.04 ARM64, ROS 2 Lyrical and Gazebo Sim 10.5 Jetty. This workspace comes from Ruijun's Ubuntu backup `Group17_Forklift_Baseline_20261108_221145.tar.gz`. The Week 7 package adds the pallet marker and setup instructions.

## Get the workspace

If you received `Group17_Forklift_Week7_EN.zip`, put it on the Ubuntu Desktop and extract it into your home directory:

```bash
python3 -m zipfile -e "$HOME/Desktop/Group17_Forklift_Week7_EN.zip" "$HOME"
```

If you received a GitHub link, accept the repository invitation and use **Code → Download ZIP**, or clone the repository. The commands below assume the workspace folder is `~/Group17_Forklift_Week7`. Use your actual path if you saved it elsewhere.

## Build

Run these commands in Ubuntu with ROS 2 Lyrical installed:

```bash
cd "$HOME/Group17_Forklift_Week7"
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

In a second terminal:

```bash
source /opt/ros/lyrical/setup.bash
source "$HOME/Group17_Forklift_Week7/install/setup.bash"
ros2 control list_controllers
ros2 run group17_forklift smoke_test.py --sensors --timeout 60
```

The three controllers should be active. The smoke test checks sensor data, clock, joint states and TF. To inspect the marker, use the `rviz:=true` launch option and add an **Image** display for `/camera2/image_raw` with Best Effort reliability. Follow the range and test instructions in [Marker specification](docs/MARKER_SPEC.md). Set `pallet_marker:=false` for the original pallet appearance.

The imported Ubuntu version passed driving, full unloaded lift travel, sensor checks, manual pallet pickup and a loaded turn. The generated model and marker in this shared package have passed static checks. First use in Gazebo needs a camera check with the marker enabled. See [Validation](docs/VALIDATION.md) for the evidence and scope.

- [ROS interfaces](docs/INTERFACES.md)
- [Pallet marker and detection test](docs/MARKER_SPEC.md)
- [Week 7 handoff](docs/TEAM_HANDOFF.md)
