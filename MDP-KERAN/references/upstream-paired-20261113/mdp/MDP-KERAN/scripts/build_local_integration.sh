#!/usr/bin/env bash
set -e
cd -- "$(dirname -- "$0")/.."
source scripts/local_env.sh
team="${1:-$PWD/local_integration/team-slam}"
if [[ ! -d "$team/src/group17_localisation" ]]; then
  echo 'Missing local SLAM checkout. Pass the team checkout directory as argument.' >&2
  exit 1
fi
bash scripts/prepare_forklift.sh "$team" "$PWD/local_integration/forklift"
colcon --log-base local_integration/slam-log build --base-paths "$team/src/group17_localisation" --build-base local_integration/slam-build --install-base local_integration/slam-install
colcon --log-base local_integration/log build --base-paths src --build-base local_integration/build --install-base local_integration/install
