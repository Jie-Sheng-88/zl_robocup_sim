#!/usr/bin/env bash
# Standalone build of the frozen interface packages: robot_interfaces / yesense_interface
#
# Purpose: let robocup_demo/brain compile even when the root repo has not fetched the zl_robot sources.
# Key point: build/install prefixes both live inside this directory; never reuse zl_robot/install or
#       robocup_demo/install, to avoid two copies of the same-named packages' message definitions in one AMENT prefix.
set -euo pipefail

HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"

if [ ! -f /opt/ros/humble/setup.bash ]; then
  echo "[ERR] 未找到 /opt/ros/humble/setup.bash，无法构建接口包" >&2
  exit 1
fi

# shellcheck disable=SC1091
# ROS's setup.bash references undefined variables (AMENT_TRACE_SETUP_FILES etc.), so -u must be turned off first
set +u
source /opt/ros/humble/setup.bash
set -u

colcon build \
  --base-paths "$HERE/src" \
  --build-base "$HERE/build" \
  --install-base "$HERE/install" \
  --symlink-install \
  "$@"

echo "[OK] 冻结接口包已构建，使用方式：source $HERE/install/setup.bash"

# Self-check: the snapshot install must not reference zl_robot/install (otherwise sourcing the snapshot would pull in the real zl prefix
# as well, causing duplicate robot_interfaces/yesense_interface packages).
if grep -rq "zl_robot/install" "$HERE/install" 2>/dev/null; then
  echo "[WARN] 快照 install 中出现了 zl_robot/install 引用，请在新 shell（未 source zl_robot）中重建：" >&2
  echo "[WARN]   rm -rf $HERE/build $HERE/install && bash $HERE/build.sh" >&2
fi
