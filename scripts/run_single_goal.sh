#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")/.."; set +u; source "${NJNU_ROS_SETUP:-/opt/ros/jazzy/setup.bash}"; source install/setup.bash; set -u
ros2 run njnu_nav2_course_project baseline_single_goal --ros-args "$@"
