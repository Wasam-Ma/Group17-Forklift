# Offline preparation checks — 16 November 2026

Environment: macOS, Python 3.14; ROS 2 and Gazebo were unavailable.

For each prepared profile:
- Vision numeric/wrapper regression: 51 tests passed (ROS wrappers stubbed).
- Localisation/mapping numeric/wrapper regression: 94 tests passed (ROS wrappers stubbed).
- Closed-room model/launch regression: 9 tests passed (launch wrappers stubbed).
- All Python source parsed/compiled and build.sh passed bash syntax checks.
- Jazzy closed-room history test normalizes only the documented SDF version and mesh-URI serialization before comparing original Jetty hashes.
- Generated robot and world geometry match across profiles after normalizing those compatibility serialization differences.

Additional shared algorithm smoke checks:
- MDP and A*: open and obstacle-detour grids produced valid paths, unreachable grids returned unreachable (6 cases).
- Path tracking at the goal returned zero velocity and completion.

The full mdp_keran pytest suite was not rerun: pytest and ROS runtime dependencies were unavailable in this preparation environment.
No colcon build, dependency installation, actual OpenCV image/TF callback run, DDS test, Gazebo startup, live controller handover, or autonomous mission acceptance was performed here.
Historical source evidence is retained but is not a test of these new integration commits.

