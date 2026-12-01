#!/usr/bin/env bash
set -euo pipefail

ROOT="$(cd "$(dirname "$0")/.." && pwd)"
cd "$ROOT"

if [[ "$(uname -s)" != "Linux" ]]; then
  echo "ERROR: 本脚本必须在课程 Ubuntu/WSL2/Colima 内运行，不能直接在 Windows 或 macOS 宿主机运行。" >&2
  exit 2
fi

case "$ROOT" in
  /mnt/[a-zA-Z]/*|/mnt/hgfs/*|/media/sf_*/*)
    echo "ERROR: 当前工程位于宿主机共享目录：$ROOT" >&2
    echo "请先复制到 ~/course_ws/NJNU_Nav2_Course_Project_Student，再重新运行。" >&2
    exit 3
    ;;
esac

required=(
  README.md
  requirements-offline.txt
  config/waypoint_catalog.yaml
  scripts/run_nav2.sh
  src/njnu_nav2_course_project/launch
  src/njnu_nav2_course_project/njnu_nav2_course_project/student_extensions.py
)
for item in "${required[@]}"; do
  if [[ ! -e "$item" ]]; then
    echo "ERROR: 发布包不完整，缺少 $item" >&2
    exit 4
  fi
done

# Windows extraction normally preserves bytes, but this repairs files that were
# passed through an editor configured for CRLF. The script itself is always
# invoked as `bash scripts/prepare_project.sh`, so an executable bit is not needed.
find scripts src tests -type f \( -name '*.sh' -o -name '*.py' -o -name '*.yaml' -o -name '*.xml' \) \
  -exec sed -i 's/\r$//' {} +
chmod 755 scripts/*.sh scripts/*.py
find src -type f -name '*.py' -exec chmod 644 {} +
mkdir -p results/M0 results/M1 results/M2 results/M3 results/M4 results/M5 results/M6 results/M7 results/validation

python3 - <<'PY'
missing = []
for module in ("yaml", "PIL"):
    try:
        __import__(module)
    except ImportError:
        missing.append(module)
if missing:
    raise SystemExit(
        "ERROR: 缺少离线校验依赖 " + ", ".join(missing) +
        "。课程 Ubuntu 中执行：sudo apt install -y python3-yaml python3-pil"
    )
PY

echo "Project preparation PASS."
echo "Next: source "${NJNU_ROS_SETUP:-/opt/ros/jazzy/setup.bash}" && bash scripts/check_environment.sh"
