#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")/.."
PLANNER=""; CONTROLLER=""; RVIZ=True; KEEPOUT=""; PROFILE=""; DRY_RUN=False
while [[ $# -gt 0 ]]; do
  case "$1" in
    --planner) [[ $# -ge 2 ]] || { echo "ERROR: --planner requires a value" >&2; exit 2; }; PLANNER="$2"; shift 2;;
    --controller) [[ $# -ge 2 ]] || { echo "ERROR: --controller requires a value" >&2; exit 2; }; CONTROLLER="$2"; shift 2;;
    --no-rviz) RVIZ=False; shift;;
    --keepout) [[ $# -ge 2 ]] || { echo "ERROR: --keepout requires a mask path" >&2; exit 2; }; KEEPOUT="$2"; shift 2;;
    --profile) [[ $# -ge 2 ]] || { echo "ERROR: --profile requires a YAML path" >&2; exit 2; }; PROFILE="$2"; shift 2;;
    --dry-run) DRY_RUN=True; shift;;
    -h|--help)
      echo "Usage: bash scripts/run_nav2.sh [--profile FILE] [--planner NAME] [--controller NAME] [--keepout MASK] [--no-rviz] [--dry-run]"
      exit 0;;
    *) echo "ERROR: unknown argument: $1" >&2; exit 2;;
  esac
done

PROFILE_MASK=""
if [[ -n "$PROFILE" ]]; then
  if ! DEFAULTS="$(python3 scripts/profile_launch_defaults.py "$PROFILE")"; then
    echo "ERROR: cannot read launch defaults from profile: $PROFILE" >&2
    exit 3
  fi
  IFS=$'\t' read -r PROFILE_PLANNER PROFILE_CONTROLLER PROFILE_MASK <<<"$DEFAULTS"
  [[ -n "$PLANNER" ]] || PLANNER="$PROFILE_PLANNER"
  [[ -n "$CONTROLLER" ]] || CONTROLLER="$PROFILE_CONTROLLER"
fi
[[ -n "$PLANNER" ]] || PLANNER=navfn_astar
[[ -n "$CONTROLLER" ]] || CONTROLLER=rpp

case "$PLANNER" in navfn_astar|navfn_dijkstra|smac2d|theta_star) ;; *) echo "ERROR: unsupported planner: $PLANNER" >&2; exit 4;; esac
case "$CONTROLLER" in rpp|dwb) ;; *) echo "ERROR: unsupported controller: $CONTROLLER" >&2; exit 4;; esac
if [[ -n "$KEEPOUT" && ! -f "$KEEPOUT" ]]; then
  echo "ERROR: keepout mask not found: $KEEPOUT" >&2
  exit 5
fi

RUNTIME="/tmp/njnu_nav2_${PLANNER}_${CONTROLLER}_$$_params.yaml"
ARGS=(--planner "$PLANNER" --controller "$CONTROLLER" --out "$RUNTIME")
[[ -n "$KEEPOUT" ]] && ARGS+=(--keepout)
python3 scripts/make_runtime_params.py "${ARGS[@]}"
echo "Effective configuration: planner=$PLANNER controller=$CONTROLLER profile=${PROFILE:-none} keepout=${KEEPOUT:-disabled} rviz=$RVIZ"
if [[ -n "$PROFILE_MASK" && -z "$KEEPOUT" ]]; then
  echo "Profile keepout_mask=$PROFILE_MASK (not enabled; M6/M7 must pass --keepout explicitly)."
fi
if [[ "$DRY_RUN" == True ]]; then
  rm -f "$RUNTIME"
  echo "DRY RUN PASS"
  exit 0
fi

if [[ ! -f "${NJNU_ROS_SETUP:-/opt/ros/jazzy/setup.bash}" ]]; then
  echo "ERROR: /opt/ros/jazzy/setup.bash not found; enter the course Ubuntu environment." >&2
  exit 6
fi
if [[ ! -f install/setup.bash ]]; then
  echo "ERROR: install/setup.bash not found; run bash scripts/build_ws.sh first." >&2
  exit 7
fi
set +u; source "${NJNU_ROS_SETUP:-/opt/ros/jazzy/setup.bash}"; set -u
set +u; source install/setup.bash; set -u
MAP="$(pwd)/maps/course_map.yaml"
# nav2_loopback_sim 只有在收到 /initialpose 后才发布 map->odom；
# 若等 Nav2 生命周期启动后再发，costmap 会因缺少 TF 超时并中止 bringup。
# 以 2 Hz 发 20 次（约 10 秒）覆盖启动窗口，避免 300 条日志刷屏。
ros2 topic pub -r 2 --times 20 /initialpose geometry_msgs/msg/PoseWithCovarianceStamped \
  "{header: {frame_id: map}, pose: {pose: {position: {x: -4.7, y: -3.1, z: 0.0}, orientation: {z: 0.0, w: 1.0}}}}" \
  >"${ROS_LOG_DIR:-/tmp}/njnu_initialpose_$$.log" 2>&1 &
if [[ -n "$KEEPOUT" ]]; then
  MASK="$KEEPOUT"; [[ "$MASK" != /* ]] && MASK="$(pwd)/$MASK"
  exec ros2 launch njnu_nav2_course_project course_keepout.launch.py map:="$MAP" params_file:="$RUNTIME" keepout_mask:="$MASK" use_rviz:="$RVIZ" use_composition:=True
else
  exec ros2 launch nav2_bringup tb3_loopback_simulation.launch.py map:="$MAP" params_file:="$RUNTIME" use_rviz:="$RVIZ" use_composition:=True
fi
