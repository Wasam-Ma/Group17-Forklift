#!/usr/bin/env bash
# Launch one independent acceptance scene. No navigation or actuator commands.
set -euo pipefail
MAP_ROOT="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
MAP_SCENE="${1:-01_open}"
if [[ "$MAP_SCENE" == '--help' || "$MAP_SCENE" == '-h' ]]; then
  echo 'Usage: bash run_scene.sh [01_open|02_static_obstacles|03_cluttered] [--headless] [--domain N] [--seed N] [--partition NAME]'
  exit 0
fi
if (($#)); then shift; fi
MAP_GUI=true
MAP_DOMAIN=219
MAP_SEED=17001
MAP_PARTITION=""
while (($#)); do
  case "$1" in
    --headless) MAP_GUI=false; shift ;;
    --domain) MAP_DOMAIN="$2"; shift 2 ;;
    --seed) MAP_SEED="$2"; shift 2 ;;
    --partition) MAP_PARTITION="$2"; shift 2 ;;
    *) echo "Unknown option: $1" >&2; exit 2 ;;
  esac
done
case "$MAP_SCENE" in
  01_open|02_static_obstacles|03_cluttered) ;;
  *) echo 'Unknown scene. Run bash run_scene.sh --help.' >&2; exit 2 ;;
esac
export MAP_SESSION_ID="$(python3 -c 'import uuid;print(uuid.uuid4().hex)')"
MAP_RUNTIME="$MAP_ROOT/runtime/$MAP_SESSION_ID"
mkdir -p "$MAP_RUNTIME"/{tmp,ros-home,ros-log,gz-home,cache,config,matplotlib}
export ROS_DOMAIN_ID="$MAP_DOMAIN"
export GZ_PARTITION="${MAP_PARTITION:-keran_acceptance_$MAP_SESSION_ID}"
export ROS_HOME="$MAP_RUNTIME/ros-home"
export ROS_LOG_DIR="$MAP_RUNTIME/ros-log"
export GZ_HOMEDIR="$MAP_RUNTIME/gz-home"
export XDG_CACHE_HOME="$MAP_RUNTIME/cache"
export XDG_CONFIG_HOME="$MAP_RUNTIME/config"
export MPLCONFIGDIR="$MAP_RUNTIME/matplotlib"
export TMPDIR="$MAP_RUNTIME/tmp"
export GZ_SIM_RESOURCE_PATH="$MAP_ROOT/models${GZ_SIM_RESOURCE_PATH:+:$GZ_SIM_RESOURCE_PATH}"
export FASTRTPS_DEFAULT_PROFILES_FILE="$MAP_ROOT/config/dds_udp.xml"
# Source without nounset: ROS setup scripts may read optional variables.
set +u
source "/opt/ros/${ROS_DISTRO:-jazzy}/setup.bash"
set -u
echo "Scene=$MAP_SCENE domain=$ROS_DOMAIN_ID partition=$GZ_PARTITION seed=$MAP_SEED"
python3 "$MAP_ROOT/scripts/ensure_domain_idle.py"
exec ros2 launch "$MAP_ROOT/acceptance.launch.py" "scene:=$MAP_SCENE" "gui:=$MAP_GUI" "seed:=$MAP_SEED"
