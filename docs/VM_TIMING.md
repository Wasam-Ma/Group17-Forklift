## VM timing adjustment (opt-in; not yet live accepted)

The recorded filter gap was 0.358860167 s of wall time but only 0.102 s of simulated measurement age. The former exceeded the original 0.35 s watchdog. The wheel and IMU also had approximately 0.35 s wall gaps. Shared VM scheduling or rendering delay is plausible; the record alone does not prove an EKF defect or a specific OS cause.

`fusion_wall_timeout` now separates monotonic arrival time from simulated timestamp freshness. Existing defaults remain 0.35 s. An explicit candidate profile for the reference VM is:

```bash
ros2 launch group17_localisation localisation.launch.py fusion_wall_timeout:=0.75
```

When using the updated Imi branch, match the heartbeat budget explicitly:

```bash
ros2 launch group17_forklift vision.launch.py fusion_wall_timeout:=0.75
```

A 0.75 s wall budget can delay a missing-arrival fault compared with 0.35 s. It is a provisional VM setting, not an accuracy improvement or a universally safe value. The simulated data-age limit stays 0.35 s upstream. Vision stamp-age, image/odometry/control watchdogs retain their existing limits; a longer arrival budget does not guarantee continuous docking. Fault latching, timestamp preservation, future/replayed-data rejection and velocity handover remain enabled. Restart a latched pipeline while stopped; do not attempt motion in FAULT.


Offline validation: 51 vision tests passed; the opt-in VM profile has not been accepted in live Gazebo. Defaults are unchanged.
