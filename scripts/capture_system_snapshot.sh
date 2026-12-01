#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")/.."; set +u; source "${NJNU_ROS_SETUP:-/opt/ros/jazzy/setup.bash}"; source install/setup.bash; set -u
mkdir -p results/M0
ros2 run njnu_nav2_course_project system_snapshot --out results/M0
rm -f frames.pdf
if ! ros2 run tf2_tools view_frames >/tmp/njnu_view_frames.log 2>&1; then
  echo "ERROR: TF graph generation failed; see /tmp/njnu_view_frames.log" >&2
  exit 5
fi
# Jazzy 的 tf2_tools 输出 frames_<timestamp>.pdf；旧版输出 frames.pdf。两者都兼容。
NEWEST_PDF="$(ls -t frames_*.pdf frames.pdf 2>/dev/null | head -n 1 || true)"
if [[ -z "$NEWEST_PDF" || ! -s "$NEWEST_PDF" ]]; then
  echo "ERROR: tf2_tools did not create a non-empty frames PDF" >&2
  exit 6
fi
mv "$NEWEST_PDF" results/M0/tf_frames.pdf
rm -f frames_*.gv frames_*.pdf frames.gv frames.pdf
echo "Snapshot saved under results/M0"
