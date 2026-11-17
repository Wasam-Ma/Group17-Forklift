# Docking R3: accepted insertion run, 17 November 2026

## Insertion contract

Camera 2 aligns with ArUco ID 17 (0.10 m), approaching a 0.25 m **fork-tip to
pallet-entry** gap. Five distinct accepted observations must satisfy the
centering, heading and gap limits. At handover the controller captures the fused
wheel/IMU odometry origin and calculates travel as the measured gap plus 0.50 m.
Wheel odometry measures travel; IMU-assisted fusion supports heading control.

During INSERT, seeing the full marker is **not required**. Completion of bounded
travel sets `/docking/status` to `DONE`, `inserted=true`, and publishes
`/task/insertion_ok=true`. The controller sends a stop and releases velocity
ownership. Sensor-health, odometry freshness, deviation and progress checks
remain active. Marker loss before the accepted handover still stops alignment.

`inserted=true` means the insertion controller completed its travel. It is not
`pickup_ok`: raising an empty fork cannot prove a pallet was collected. The
existing marker-based pickup verifier remains a separate, unfinished integration
item for close-range occlusion. It does not gate insertion completion and has
not been replaced by unconditional success in this revision.

## User-observed run on Lyrical/Jetty

- Fusion READY, docking DONE, aligned and inserted true.
- Handover gap 0.264421 m; target insertion travel 0.764421 m; measured fused travel
  0.760507 m; remaining 0.003914 m, inside the existing 4 mm completion threshold.
- Vision ended with `marker_not_uniquely_visible`; bounded insertion completed.
- The subsequent manual lift command reached 0.100 m; the user reported success.
- This was not an autonomous navigation-arrival or complete A-to-B mission test.
- Automatic pickup verification and loaded navigation/placement remain pending.

The measured insertion deviations are estimator-relative, not physical accuracy
claims. The saved [run excerpt](../validation/2026-11-17/docking_r3_user_run.json)
is transcribed from the user's terminal report; it is not an original ROS bag.

## Included working dependencies

The four docking/vision modules include image-time compensation, upright marker
fitting, bounded ambiguity handling and damped/slew-limited steering. The new
upright-fitting helper is installed beside the controller. Cameras render at
640 x 480 with matching Gazebo CameraInfo. The bounded clock-arrival queue holds
slightly future-dated samples until observed simulation time catches up; it
preserves their original timestamps and stops on invalid/expired queue entries.

The runner uses a 0.75 s wall-arrival timeout for both fusion producer and docking
consumer, retaining the separate 0.35 s ROS timestamp freshness bound. It sets
ROS_DOMAIN_ID=34 and Fast DDS LARGE_DATA, the transport profile that restored
image delivery in the user's VM. No fake observations or ground-truth steering
are introduced. Do not add a second simulator/localisation launch beside it.

## Reproduce from this branch

Close previous project launches, build this workspace with `bash build.sh`, then
run `bash run_repaired_docking.sh` from the workspace root. The runner waits for
readiness, releases the disabled navigation follower and enables docking once.
It does not command lifting or launch the full task manager. After disabling
docking, it keeps the scene open for inspection until Enter. Logs and final data
are written to a new `Group17_Docking_Check_*` folder on the Ubuntu desktop.

The Lyrical branch targets Ubuntu 26.04 / ROS 2 Lyrical / Gazebo Jetty. The Jazzy
branch carries the same portable control changes with its Jazzy/Harmonic launch
profile preserved, but **has not been live-validated** in that environment.

## Offline regression commands

```bash
python3 -m unittest discover -s src/group17_forklift/test -p 'test_*.py'
python3 -m unittest discover -s src/group17_localisation/test -p 'test_*.py'
```

These check control and timing logic with synthetic/stub inputs. They do not
replace Gazebo execution, visual inspection or physical accuracy measurements.
