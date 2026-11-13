#!/usr/bin/env bash
# Discover packages only under this workspace's src directory.
set -e
cd -- "$(dirname -- "${BASH_SOURCE[0]}")"
if [[ ! -f src/group17_forklift/package.xml ]]; then
  printf '%s\n' 'Missing src/group17_forklift/package.xml. Extract the complete workspace.' >&2
  exit 1
fi
if [[ ! -f /opt/ros/lyrical/setup.bash ]]; then
  printf '%s\n' 'ROS 2 Lyrical setup was not found at /opt/ros/lyrical/setup.bash. Run this script in Ubuntu with ROS installed.' >&2
  exit 1
fi
source /opt/ros/lyrical/setup.bash
colcon build --symlink-install --base-paths src
printf '%s\n' 'Build finished. In this terminal, source /opt/ros/lyrical/setup.bash and this workspace install/setup.bash before launching.'
