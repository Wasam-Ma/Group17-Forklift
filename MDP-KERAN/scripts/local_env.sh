#!/usr/bin/env bash
# Source this file before local integration commands.
MDP_LOCAL_ROOT="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
source /opt/ros/jazzy/setup.bash
for mdp_overlay in forklift/install slam-install task-install install; do
  if [[ -f "$MDP_LOCAL_ROOT/local_integration/$mdp_overlay/setup.bash" ]]; then
    source "$MDP_LOCAL_ROOT/local_integration/$mdp_overlay/setup.bash"
  fi
done
export TMPDIR="$MDP_LOCAL_ROOT/local_integration/tmp"
export ROS_LOG_DIR="$MDP_LOCAL_ROOT/local_integration/ros-log"
export ROS_HOME="$MDP_LOCAL_ROOT/local_integration/ros-home"
export MPLCONFIGDIR="$MDP_LOCAL_ROOT/local_integration/matplotlib"
export GZ_HOMEDIR="$MDP_LOCAL_ROOT/local_integration/gz-home"
export XDG_CACHE_HOME="$MDP_LOCAL_ROOT/local_integration/cache"
export FASTRTPS_DEFAULT_PROFILES_FILE="$MDP_LOCAL_ROOT/src/mdp_keran/config/dds_udp.xml"
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-87}"
mkdir -p "$TMPDIR" "$ROS_LOG_DIR" "$ROS_HOME" "$MPLCONFIGDIR" "$XDG_CACHE_HOME"
