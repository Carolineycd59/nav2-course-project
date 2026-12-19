#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")/.."; set +u; source "${NJNU_ROS_SETUP:-/opt/ros/jazzy/setup.bash}"; source install/setup.bash; set -u
BAG="${1:?usage: run_slam_dataset.sh datasets/slam_A [output_prefix]}"; PREFIX="${2:-results/M2/map_$(date +%Y%m%d_%H%M%S)}"; mkdir -p "$(dirname "$PREFIX")"
ros2 launch slam_toolbox online_async_launch.py slam_params_file:="$(realpath config/slam/mapper_params.yaml)" use_sim_time:=true >/tmp/njnu_slam.log 2>&1 & SLAMPID=$!
cleanup(){ kill -INT "$SLAMPID" >/dev/null 2>&1 || true; wait "$SLAMPID" >/dev/null 2>&1 || true; }; trap cleanup EXIT
sleep 3
ros2 bag play "$(realpath "$BAG")" --clock
sleep 2
ros2 run nav2_map_server map_saver_cli -f "$PREFIX"
cleanup; trap - EXIT
echo "Saved map: ${PREFIX}.pgm / ${PREFIX}.yaml"
