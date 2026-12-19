#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")/.."; set +u; source "${NJNU_ROS_SETUP:-/opt/ros/jazzy/setup.bash}"; source install/setup.bash; set -u
PROFILE="${1:-profiles/example_student_profile.yaml}"; shift || true
OUT_ROOT="${NJNU_PATROL_OUT_ROOT:-results/M5}"
OUT="$OUT_ROOT/$(basename "$PROFILE" .yaml)_$(date +%Y%m%d_%H%M%S)"
ros2 run njnu_nav2_course_project patrol_manager --ros-args -p profile_file:="$PROFILE" -p catalog_file:="config/waypoint_catalog.yaml" -p output_dir:="$OUT" "$@"
echo "Results: $OUT"
