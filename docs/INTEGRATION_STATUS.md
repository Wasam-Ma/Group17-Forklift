## Lift completion contract (17 November update)

The default post-insertion result is now `LIFTED`, confirmed by the existing lift-joint feedback after a lift command. It no longer requires a fully visible marker or `/task/pickup_ok`. `/task/lifted` and `/lift/status` report action completion, not independent pallet-retention verification. See [LIFT_COMPLETION.md](LIFT_COMPLETION.md) for the current contract; this supersedes older visual pickup-gate descriptions below.

# Integration status — 16 November 2026

This is an assembled development baseline, not a successful full mission.
No live ROS/Gazebo runtime was available on the Mac used to prepare these commits.

## Source attribution and selection

| Component | Source branch / pinned commit | Integration selection |
| --- | --- | --- |
| Robot baseline | main / 4350449092ef54176515e9fea897b080d69cf59f | Meshes, parameters and control tools retained |
| SLAM, guarded wheel/IMU fusion, closed-room fixture | sushma-localisation-slam / 65ee073f1bfd8a3d68ce0fb89e95928761eb6a81 | Source and historical map evidence included |
| MDP, A*, follower, exploration | mdp / e7a548e6dd87908caeb81ae8b1b3f51ce78c270f | Package moved from MDP-KERAN/src/mdp_keran to src/mdp_keran; copied reference repos and build products omitted |
| Vision helpers | feature/Imi-Detection / 44b3276afedcce7c708a5c325a46bdf9a83e3762 | Existing alignment, verification, vision_core, launch and tests retained |
| Detector | feature/Imi-Detection / a845a6e23c2b0bc076e788e2f226d4248777b803 | Earlier repaired detector deliberately restored: latest replacement mixed driving/pickup into detection and removed the pose inputs consumed by the helpers |
| Task manager v1 | feature/task-manager / d4d26c81cf9d92afbd92dcfe2ae28838a105d17b | Attribution retained; mock inputs now false by default; not automatically launched |
| Geometry / B references | docs/geometry-handoff / 37b37da5e60ede9a8887dcbe3eaccab4522eff75 | Documentation and measurement tools retained |

Contributor branches and main are unchanged by this integration. Merge-parent
history preserves the source commits; the table explains selective file choices.
Historical test logs only support their original source versions and conditions.

## Runtime profiles

- Lyrical/Jetty: Ubuntu 26.04, Sim 10, generated SDF 1.12 and file URIs retained.
- Jazzy/Harmonic: Ubuntu 24.04, Sim 8, generated SDF 1.9 and absolute mesh paths;
  launch failure uses LogInfo plus Shutdown because LogError is unavailable there.
  This follows Keran's recorded compatibility-copy changes, with a new live test pending.
- Build script explicitly selects the distribution matching the branch.
- Python/shell text uses LF; Linux executable bits are set on installed tools.
- Common integration.launch.py starts one simulator and one localisation stack,
  with optional vision and disabled navigation; no mock or task execution by default.

## Remaining integration work

1. Build and run the new exact branch commit in each Ubuntu environment. Check
   controllers, clock, images/CameraInfo, TF authorities and sustained fusion READY.
2. Validate the restored Camera 2 detector, marker range and TF, then enabled
   alignment/insertion and watchdog/abort behaviour on the current collision model.
3. Resolve post-insertion marker occlusion. Joint height alone is not pickup proof.
4. Extend the v1 task manager: current-goal handover, explicit docking activation,
   controller release, cancel/retry and fresh run-scoped feedback. It currently stops
   at pickup; transport, placement and reverse withdrawal remain to be implemented.
5. Validate loaded footprint, a reachable B route and actual placement/withdrawal.
6. Exploration provider is present but not yet connected to a complete mission.
   Unknown cells stay blocked. High LiDAR cannot certify low obstacles.

No full autonomous pickup or transfer, runtime port acceptance, or localisation
accuracy is claimed by creating these branches.

## 17 November: successful bounded docking insertion on the reference VM

The user ran docking repair R3 on Ubuntu 26.04/Lyrical/Jetty: fusion READY,
docking DONE, inserted true, followed by a manual lift reaching 0.100 m and
user-reported success. See [the run scope and exact values](DOCKING_R3.md).
This updates the earlier baseline notes, not the completion status of the full
mission. Navigation arrival, automatic pickup verification, loaded transport
and placement remain unaccepted. Jazzy/Harmonic runtime remains untested.
