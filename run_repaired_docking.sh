#!/usr/bin/env bash
set -euo pipefail
forklift_workspace="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
set +u
source /opt/ros/lyrical/setup.bash
source "$forklift_workspace/install/setup.bash"
set -u
export ROS_DOMAIN_ID=34
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export FASTDDS_BUILTIN_TRANSPORTS=LARGE_DATA
export QT_QPA_PLATFORM=xcb
export LIBGL_ALWAYS_SOFTWARE=1
export PYTHONUNBUFFERED=1
exec python3 "$forklift_workspace/run_repaired_docking.py" --workspace "$forklift_workspace"
