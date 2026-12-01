#!/usr/bin/env bash
set -euo pipefail
EXPECTED_DISTRO=jazzy
if [[ "$(uname -s)" != "Linux" ]]; then
  echo "ERROR: ROS course commands must run inside Ubuntu, not directly on the host OS."; exit 1
fi
echo "Platform: $(uname -s) $(uname -m)"
if ! command -v ros2 >/dev/null 2>&1; then
  echo "ERROR: ros2 not found. In the course VM run: source "${NJNU_ROS_SETUP:-/opt/ros/jazzy/setup.bash}""; exit 2
fi
if [[ "${ROS_DISTRO:-}" != "$EXPECTED_DISTRO" ]]; then
  echo "ERROR: expected ROS_DISTRO=jazzy, got ${ROS_DISTRO:-unset}"; exit 3
fi
pkgs=(nav2_bringup nav2_loopback_sim nav2_minimal_tb3_sim nav2_simple_commander nav2_map_server nav2_navfn_planner nav2_smac_planner nav2_theta_star_planner nav2_regulated_pure_pursuit_controller nav2_dwb_controller nav2_route nav2_collision_monitor nav2_velocity_smoother opennav_docking slam_toolbox rviz2 robot_state_publisher tf2_tools rosbag2_transport)
missing=0
for pkg in "${pkgs[@]}"; do
  if ros2 pkg prefix "$pkg" >/dev/null 2>&1; then printf 'OK      %s\n' "$pkg"; else printf 'MISSING %s\n' "$pkg"; missing=1; fi
done
python3 - <<'PY_CHECK'
import sys, yaml, PIL
from PIL import Image
if sys.version_info < (3,10):
    raise SystemExit('ERROR: Python 3.10 or newer is required')
print('Python:',sys.version.split()[0]); print('PyYAML:',yaml.__version__); print('Pillow:',PIL.__version__)
PY_CHECK
printf 'RAM: '; free -h | awk 'NR==2{print $2 " total, " $7 " available"}'
printf 'Disk: '; df -h . | awk 'NR==2{print $4 " free"}'
if [[ $missing -ne 0 ]]; then
  echo "ERROR: missing ROS packages. Use the frozen course Ubuntu image; students should not mix-install another ROS distribution."; exit 4
fi
echo "Environment check PASS."
