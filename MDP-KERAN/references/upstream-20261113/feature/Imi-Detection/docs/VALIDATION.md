# Validation

## Ubuntu reference run

Ruijun reported these results on Ubuntu 26.04 ARM64, ROS 2 Lyrical and Gazebo Sim 10.5 before creating the 8 November backup:

- Gazebo driving, the three active controllers and the full unloaded lift stroke.
- The sensor smoke test, with all 21 checks passing. Checks covered the clock, joint states, odometry, IMU, LiDAR, both cameras, CameraInfo and TF.
- Manual alignment, fork insertion and pickup of the simulated pallet.
- A loaded turn with 359.05° accumulated wheel odometry. The left and right drive wheels turned in opposite directions, and the rear caster swivelled and rolled. Ruijun observed that the pallet stayed on the forks.

## Week 7 package

The static check report is `validation_report.json`. The shared package is based on the exact Ubuntu source backup. Package preparation checks cover Python syntax, generated URDF and SDF, installed helper references, the visual marker pattern and its fit on the pallet, and comparisons of the generated robot, controller and sensor settings with the backup.

The first Ubuntu check for this package is the live camera 2 image and detection of ID 17. Run the normal smoke test alongside the camera check. Complete the autonomy and pickup verification tests during module integration.
