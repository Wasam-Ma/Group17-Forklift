# Mapping handoff — 13 November 2026

## Observed on the reference Ubuntu VM

The initial, earlier capture passed the data/TF/fusion checks. The latest paired capture (`Group17_PairedMap_20261113_023902`) returned exit 2: filtered-output freshness and fusion READY did not pass. Its coverage audit was run separately. See the user-provided terminal transcript and extracted JSON beside this document.

Coverage-only results on that exact map revision:

| Review pose | Unknown cells in review disk | Result |
|---|---:|---|
| Current base | 0 | Pass |
| Pre-docking, 0.20 m gap | 0 | Pass |
| B pre-placement, loaded | 0 | Pass |
| B placement, loaded | 0 | Pass |
| B withdrawn, unloaded | 4 | Pending |

These are disk coverage checks, not executed paths, collision approval or localisation accuracy measurements. World/map pairing is a stationary snapshot, not a verified global calibration. Low obstacles, marker capture, continuous unloaded/loaded routes, autonomous pickup and placement still require integration acceptance. Unknown cells were not edited into free space.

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

## Uploaded evidence and remaining artifacts

The latest audit and terminal transcript are uploaded here. The raw latest `snapshot.json`, `session.json`, `map.pgm` and `map.yaml` remain in the VM capture directory; they are not reproduced by the audit. The separately committed `mapping_handover/forklift_first_handoff.*` files are an earlier preliminary map, with a different origin/revision. Do not combine them with the latest audit as though they match.

## Bounded validation of this change

94 localisation/mapping offline tests and 51 vision offline tests passed on host Python 3.14. No repeated live driving or pickup tests were performed for this patch. Added checks cover separate wall/simulation deadlines, paused simulation, latched faults and the configurable consumer heartbeat. ROS launch execution and the 0.75 s VM profile remain unverified live.
