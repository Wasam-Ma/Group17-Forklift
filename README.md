# Group 17 Autonomous Forklift

ROS 2 and Gazebo simulation of an autonomous forklift operating in an initially unknown indoor environment. The full mission builds a map from onboard sensing, picks up a pallet, searches for delivery area B, places the pallet, withdraws the forks, checks placement with Camera 1 and returns to spawn.

The final report uses [tested software revision `d897f09`](https://github.com/Wasam-Ma/Group17-Forklift/tree/d897f091a4ca555d9194bf00f59b2c3d0ebcad9b) on Ubuntu 26.04, ROS 2 Lyrical and Gazebo Jetty.

## Build

```bash
git clone --branch submission https://github.com/Wasam-Ma/Group17-Forklift.git
cd Group17-Forklift
source /opt/ros/lyrical/setup.bash
# Run sudo rosdep init once if rosdep has not been initialised.
rosdep update
rosdep install --from-paths src --ignore-src -r -y --rosdistro lyrical
bash build.sh
source install/setup.bash
```

Build in a fresh workspace for this ROS distribution. The four runtime packages are under `src/`: `group17_forklift`, `group17_localisation`, `mdp_keran` and `group17_task_manager`. The source and build script are carried over verbatim from the tested revision. [Development notes, archived maps and earlier validation files](https://github.com/Wasam-Ma/Group17-Forklift/tree/integration/lyrical-jetty) are available on the integration branch.

## Run an autonomous mission

Select one layout and planner per launch. Run the command from the sourced workspace in a graphical Ubuntu session.

| Layout | `map_layout` | Planner settings |
| --- | --- | --- |
| Map 1, 10 × 10 m baseline | `baseline` | `astar`, `mdp` |
| Map 2, 10 × 10 m obstacle course | `maze` | `astar`, `mdp` |
| Map 3, low-wall enclosure demonstration | `maze_low_wall` | Demonstration |
| 50 × 50 m factory demonstration | `factory_50m` | `astar` |

```bash
layout=baseline   # use maze for Map 2
planner=astar     # use mdp for the MDP condition
run_dir=$(mktemp -d /tmp/group17-run.XXXXXX)

ROS_DOMAIN_ID=34 RMW_IMPLEMENTATION=rmw_fastrtps_cpp \
  FASTDDS_BUILTIN_TRANSPORTS=LARGE_DATA QT_QPA_PLATFORM=xcb \
  LIBGL_ALWAYS_SOFTWARE=1 GALLIUM_DRIVER=llvmpipe \
  ros2 launch group17_forklift integration.launch.py \
  map_layout:="$layout" vision:=true autonomous_mapping:=true auto_pickup:=true \
  autonomous_planner:="$planner" fusion_wall_timeout:=0.75 \
  survey_output:="$run_dir/survey"
```

The benchmark and factory demo used Mesa software rendering in the Ubuntu VM. Start each run in a fresh simulator session and run only one launch at a time. The 80-run benchmark used 20 launches per map and planner combination and a 480 s wall-clock cutoff applied by the batch runner. A completed mission required pickup, verified placement and return to spawn. Map 3 and the factory layout were demonstration scenarios outside those 80 runs.

## Benchmark results

Each planner ran 20 times per layout. Median wall time is calculated over completed missions.

| Layout | Planner | Completed | Median wall time |
| --- | --- | ---: | ---: |
| Map 1, open room | A* | 18/20 | 168.2 s |
| Map 1, open room | MDP | 19/20 | 160.2 s |
| Map 2, interior obstacles | A* | 15/20 | 240.4 s |
| Map 2, interior obstacles | MDP | 19/20 | 320.6 s |

The forklift completed 71 of 80 trials. In Map 2 the MDP configuration completed four more missions, and its successful runs took 80.2 s longer at the median. The measured time includes exploration, pickup, transport, delivery verification and return.

## Lift feedback

`LIFTED` confirms completion of the commanded lift through joint feedback. An independent pallet-retention check is a separate observation. See [the lift completion contract](https://github.com/Wasam-Ma/Group17-Forklift/blob/d897f091a4ca555d9194bf00f59b2c3d0ebcad9b/docs/LIFT_COMPLETION.md) and [the docking R3 notes](https://github.com/Wasam-Ma/Group17-Forklift/blob/d897f091a4ca555d9194bf00f59b2c3d0ebcad9b/docs/DOCKING_R3.md).

## Available checks

```bash
ros2 run group17_forklift smoke_test.py --sensors --timeout 60
ros2 run group17_localisation mapping_handoff.py --seconds 20 --output /tmp/group17-map-capture
```

The [integration notes at the tested revision](https://github.com/Wasam-Ma/Group17-Forklift/blob/d897f091a4ca555d9194bf00f59b2c3d0ebcad9b/docs/INTEGRATION_STATUS.md) record the component handovers. Each mission builds its map from onboard observations.
