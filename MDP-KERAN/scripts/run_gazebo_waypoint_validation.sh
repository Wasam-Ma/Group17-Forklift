#!/usr/bin/env bash
# Reproduce the pinned team scene in isolated local copies. Default: no motion.
set -eo pipefail
MDP_SCENE_ROOT="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$MDP_SCENE_ROOT"
MDP_SCENE_STAGE="${1:-stationary}"
case "$MDP_SCENE_STAGE" in
  stationary|calibrate|navigate|navigate_b|bundle) ;;
  *) echo 'Stage must be stationary, calibrate, navigate, navigate_b or bundle' >&2; exit 2 ;;
esac
MDP_SCENE_WORK="$MDP_SCENE_ROOT/work/gazebo-waypoint-runtime"
MDP_SCENE_OUTPUT="${2:-$MDP_SCENE_ROOT/evidence/gazebo_waypoint_20261114/local_$(date +%Y%m%d_%H%M%S)}"
if [[ -e "$MDP_SCENE_OUTPUT" ]]; then
  echo 'Use a new evidence output directory; existing captures are preserved' >&2
  exit 2
fi
source scripts/local_env.sh
bash scripts/prepare_forklift.sh "$MDP_SCENE_ROOT/references/upstream-paired-20261113/sushma-localisation-slam" "$MDP_SCENE_WORK/forklift"
python3 - "$MDP_SCENE_ROOT" "$MDP_SCENE_WORK" <<'PY'
from pathlib import Path
import shutil,sys
root,work=map(Path,sys.argv[1:])
shutil.copytree(root/'references/upstream-paired-20261113/sushma-localisation-slam/src/group17_localisation',
                work/'localisation-src/group17_localisation',dirs_exist_ok=True)
PY
colcon --log-base "$MDP_SCENE_WORK/slam-log" build \
  --base-paths "$MDP_SCENE_WORK/localisation-src" \
  --build-base "$MDP_SCENE_WORK/slam-build" --install-base "$MDP_SCENE_WORK/slam-install" \
  --packages-select group17_localisation
source "$MDP_SCENE_WORK/forklift/install/setup.bash"
source "$MDP_SCENE_WORK/slam-install/setup.bash"
ROS_DOMAIN_ID=193 ROS_LOCALHOST_ONLY=1 GZ_IP=127.0.0.1 LIBGL_ALWAYS_SOFTWARE=true \
  PYTHONDONTWRITEBYTECODE=1 python3 scripts/validate_gazebo_waypoints.py \
  --stage "$MDP_SCENE_STAGE" --output "$MDP_SCENE_OUTPUT"
