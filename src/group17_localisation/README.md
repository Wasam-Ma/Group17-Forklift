# Group 17 Forklift — Localisation and SLAM

## Overview

This package provides localisation and mapping functionality for the autonomous forklift project.

It integrates:

- Wheel odometry from the differential-drive controller
- IMU angular velocity measurements
- Extended Kalman Filter (EKF) using `robot_localization`
- LiDAR-based 2D mapping using `slam_toolbox`
- Occupancy-grid map saving

## ROS 2 Topics

| Topic | Message Type | Purpose |
|---|---|---|
| `/drive_controller/odom` | `nav_msgs/msg/Odometry` | Wheel odometry input |
| `/imu` | `sensor_msgs/msg/Imu` | IMU input |
| `/scan` | `sensor_msgs/msg/LaserScan` | LiDAR measurements |
| `/localisation/odom` | `nav_msgs/msg/Odometry` | Odometry with assigned covariance |
| `/localisation/imu` | `sensor_msgs/msg/Imu` | IMU with assigned covariance |
| `/odometry/filtered` | `nav_msgs/msg/Odometry` | EKF-filtered odometry |
| `/map` | `nav_msgs/msg/OccupancyGrid` | SLAM occupancy grid |
| `/map_metadata` | `nav_msgs/msg/MapMetaData` | Map information |

## TF Relationships

The intended transform chain is:

`map → odom → base_footprint → base_link → lidar_link`

Transform publishers:

- `map → odom`: SLAM Toolbox
- `odom → base_footprint`: Differential-drive controller
- `base_footprint → base_link`: Robot State Publisher
- `base_link → lidar_link`: Robot State Publisher

The EKF publishes `/odometry/filtered` but does not publish TF. The SLAM transform chain currently uses the drive controller's odometry rather than the EKF-filtered pose.

## Launch Instructions

From the repository root, build the packages:

```bash
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install --base-paths src
source install/setup.bash
```

Start the simulator:

```bash
ros2 launch group17_forklift sim.launch.py sensors:=true
```

In another terminal, source the environment and start localisation:

```bash
source /opt/ros/jazzy/setup.bash
source install/setup.bash
ros2 launch group17_localisation localisation.launch.py
```

The simulator and localisation launch commands must run in separate terminals.

## EKF Configuration

The EKF uses:

- Wheel odometry forward velocity
- IMU yaw angular velocity
- Two-dimensional mode
- A 30 Hz configured filter frequency

A covariance adapter republishes the sensor messages with provisional uncertainty values:

- Forward velocity variance: `0.0025 (m/s)²`
- Yaw angular velocity variance: `0.0004 (rad/s)²`

These are assumed values, not experimentally calibrated sensor noise measurements.

## SLAM Configuration

SLAM Toolbox uses:

- LiDAR topic: `/scan`
- Mapping mode: `mapping`
- Map frame: `map`
- Odometry frame: `odom`
- Robot base frame: `base_footprint`
- Maximum laser range: 15 m
- Minimum travel distance: 0.05 m
- Minimum travel heading: 0.05 rad

The reduced movement thresholds allow mapping updates after smaller robot movements, at the cost of potentially increased processing.

## Saved Maps

The `maps/` directory contains:

- `test_map.pgm` and `test_map.yaml`: Initial test map
- `improved_test_map.pgm` and `improved_test_map.yaml`: Map saved after additional robot movement and SLAM parameter adjustments

These are preliminary test maps, not validated navigation-ready maps.

## Testing Performed

- Verified wheel odometry, IMU and LiDAR topics.
- Confirmed SLAM Toolbox reached the active lifecycle state.
- Confirmed `/map` and `/map_metadata` publication.
- Confirmed EKF output on `/odometry/filtered`.
- Verified the `map → odom`, `odom → base_footprint` and `base_link → lidar_link` transforms.
- Performed a forward-motion test and observed both wheel odometry and EKF positions update.
- Performed rotation tests and observed changes in robot orientation.
- Visualised the occupancy grid and LiDAR data in RViz.
- Saved occupancy-grid test maps.

## Known Limitations

- EKF uncertainty parameters are provisional and require calibration.
- EKF-filtered odometry is not currently used as the SLAM odometry TF source.
- The saved maps have limited environmental coverage.
- Some dropped-message and scan-processing warnings were observed.
- Local simulator compatibility adjustments were needed for ROS 2 Jazzy and Gazebo Harmonic; the team's target environment may differ.
- No independent ground-truth localisation accuracy validation has been performed.
