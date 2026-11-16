# Keran navigation interface publication — 2026-11-17

This update is based on `mdp@e7a548e6dd87908caeb81ae8b1b3f51ce78c270f` and changes only `MDP-KERAN/`. Team packages, integration branches and `main` are unchanged. The package adds transport-stage guards, stationary control acquisition, startup-only footprint settings, docking-compatible candidate filtering and map-bound scene-goal previews. No Gazebo or vehicle motion was run for this update.

## Files and build

- Navigation source, launch files, configuration and tests: `MDP-KERAN/src/mdp_keran/`.
- Detailed contract and stopped loaded-profile transition: [KERAN_IMI_HANDOFF_20261117.md](KERAN_IMI_HANDOFF_20261117.md).
- Message for Imi: [IMI_MESSAGE_20261117.md](IMI_MESSAGE_20261117.md).
- Test results and source hashes: [evidence/keran_interfaces_20261117/final_summary.json](evidence/keran_interfaces_20261117/final_summary.json).

Use a separate checkout of `mdp` so that teammates' working changes are preserved:

```bash
git clone --single-branch --branch mdp https://github.com/Wasam-Ma/Group17-Forklift.git Group17-Forklift-mdp
cd Group17-Forklift-mdp
# Local build and installed-package tests used ROS 2 Jazzy.
source /opt/ros/jazzy/setup.bash
colcon build --base-paths MDP-KERAN/src --packages-select mdp_keran
source install/setup.bash
ros2 run mdp_keran scene_goals --help
```

This branch preserves its existing nested package layout. The shared root `build.sh` discovers only root-level `src/`, so use the explicit `MDP-KERAN/src` command above. To integrate into a team integration branch, transfer only this `mdp_keran` package to root-level `src/mdp_keran/`. Keep one copy of the package. Do not copy references, caches or archived ZIPs. This publication does not claim a new Lyrical/Jetty build or runtime acceptance.

After sourcing the approved simulation/SLAM overlays and checking the current map session, navigation can be started without requesting control:

```bash
ros2 launch mdp_keran navigation.launch.py footprint_profile:=unloaded enabled:=false
```

Use the handoff document for the explicit acquisition procedure. `TRANSPORT` requires a loaded startup profile and a radius checked against the actual carried-pallet pose. A goal preview does not authorize motion.

## Verification and remaining acceptance

The published package matches the validated desktop source: 219 source tests passed, 190 installed-package tests passed, and 33 installed files matched. Both disabled launch profiles passed; an unsafe loaded radius of 1.03 m was rejected. The evidence JSON records the pre-publication test snapshot, including `github_uploaded=false`; it is preserved as historical test evidence. The publication receipt records the later verified upload.

Old Candidate A/B remain unaccepted. The candidate near world `(0,0,0)`, yaw 0, with a 0.35 m fork-tip gap still needs Imi's camera/capture confirmation and joint control-handover testing. Current-session world/map registration, verified pickup and measured carried pose are required before loaded travel to B. Placement, fork lowering and fixed-heading reverse withdrawal remain outside this Follower's acceptance.

November 14 unloaded Gazebo evidence belongs to its original code. The old `MDP-KERAN-handoff.zip` is an unchanged historical archive; use the source files in this commit for this update. No new ZIP or build cache is added to GitHub. `HANDOFF_MANIFEST.json` and `SHA256SUMS` describe the current publication files.
