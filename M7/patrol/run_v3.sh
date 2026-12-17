#!/usr/bin/env bash
# A single V3 trial in a fresh output folder, with a read-only RViz view.
set -eo pipefail
cd "$(dirname "$0")/../.."
source /opt/ros/jazzy/setup.bash
source install/setup.bash
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
export OPENBLAS_NUM_THREADS=1
unset ROS_LOCALHOST_ONLY ROS_DISCOVERY_SERVER ROS_STATIC_PEERS
scene="${1:-normal}"
base="${ROS_DOMAIN_ID:-64}"
case "$scene" in
    normal) cfg=v3; export ROS_DOMAIN_ID="$base";;
    keepout) cfg=keepout; export ROS_DOMAIN_ID="$((base + 1))";;
    *) echo "Usage: bash M7/patrol/run_v3.sh [normal|keepout]" >&2; exit 2;;
esac
out="$(mktemp -d "${TMPDIR:-/tmp}/patrol_v3.XXXXXXXX")"
echo "Output: $out"
export ROS_LOG_DIR="$out/view_logs"
mkdir "$ROS_LOG_DIR"
if [[ -n "${DISPLAY:-}${WAYLAND_DISPLAY:-}" ]]; then
    python3 M7/patrol/show_patrol.py > "$out/trace.log" 2>&1 &
    trace_pid=$!
    rviz2 -d "config/views/$cfg.rviz" > "$out/rviz.log" 2>&1 &
    view_pid=$!
    trap 'kill -TERM "$trace_pid" "$view_pid" 2>/dev/null || true' EXIT
fi
python3 M7/patrol/matrix.py --bottleneck-only --base-domain "$base" \
    --out "$out" --only "$scene/v3/run_1"
cat "$out/$scene/v3/run_1/patrol.log"
cat "$out/$scene/v3/run_1/"*/summary.json
