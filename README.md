## Lift completion contract (17 November update)

The default post-insertion result is now `LIFTED`, confirmed by the existing lift-joint feedback after a lift command. It no longer requires a fully visible marker or `/task/pickup_ok`. `/task/lifted` and `/lift/status` report action completion, not independent pallet-retention verification. See [LIFT_COMPLETION.md](docs/LIFT_COMPLETION.md) for the current contract; this supersedes older visual pickup-gate descriptions below.

# Group 17 Forklift — Lyrical / Jetty integration

Latest: [17 November docking R3 and successful Lyrical insertion run](docs/DOCKING_R3.md).
Insertion completes from bounded wheel/IMU fused travel after the 25 cm visual
handover; full-marker visibility is not required during INSERT. The full
autonomous A-to-B mission and automatic pickup verification remain pending.


Integration workspace for **Ubuntu 26.04 / ROS 2 Lyrical / Gazebo Jetty (Sim 10)**.
This branch assembles the available modules; it is not a completed autonomous mission.
For Ubuntu 24.04 / Jazzy / Harmonic use `integration/jazzy-harmonic`.

## Build in a fresh terminal

```bash
source /opt/ros/lyrical/setup.bash
# Run sudo rosdep init once on a machine if it has not been initialised.
rosdep update
rosdep install --from-paths src --ignore-src -r -y --rosdistro lyrical
bash build.sh
source install/setup.bash
```

Do not reuse build/install/log from another ROS distribution. All four packages are
now under `src/`: group17_forklift, group17_localisation, mdp_keran,
group17_task_manager. The MDP-KERAN directory holds the original handoff notes and
helper scripts, not a second copy of the package. Historical scripts that build
MDP-KERAN/src or copied reference workspaces should not be used with this layout.

## Start mapping and optional module checks

```bash
ros2 launch group17_forklift integration.launch.py
# Optional stationary vision and disabled navigation follower:
ros2 launch group17_forklift integration.launch.py vision:=true navigation:=true
```

Run only one instance of the launch. Vision starts disabled for motion and the
navigation follower starts disabled. The task manager is deliberately not started:
its current version does not activate docking or implement transport/placement.
Before enabling any controller, verify fusion READY, live transforms, marker pose,
the clear swept area and exclusive ownership of velocity commands.
`fusion_wall_timeout:=0.75` is an explicit VM timing experiment, not a default or
an accuracy improvement. Keep the matching consumer and producer timeout.

## Available checks

```bash
ros2 run group17_forklift smoke_test.py --sensors --timeout 60
ros2 run group17_localisation mapping_handoff.py --seconds 20 --output /tmp/group17-map-capture
```

Use `docs/INTEGRATION_STATUS.md` for source commits, deliberate compatibility
changes, offline validation and the remaining live acceptance work. Saved maps
and historical world/map transforms are evidence, not a map supplied to a new mission.
