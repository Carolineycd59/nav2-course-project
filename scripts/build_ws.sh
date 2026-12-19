#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")/.."
set +u; source "${NJNU_ROS_SETUP:-/opt/ros/jazzy/setup.bash}"; set -u
colcon build --symlink-install --event-handlers console_direct+
echo "Build complete. Run: source install/setup.bash"
