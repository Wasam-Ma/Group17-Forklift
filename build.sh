#!/usr/bin/env bash
set -e
cd -- "$(dirname -- "${BASH_SOURCE[0]}")"
expected_ros=lyrical
if [[ ! -f /opt/ros/$expected_ros/setup.bash ]]; then
  printf 'This branch requires ROS 2 %s. Select the matching integration branch.\n' "$expected_ros" >&2
  exit 1
fi
source "/opt/ros/$expected_ros/setup.bash"
colcon build --symlink-install --base-paths src
