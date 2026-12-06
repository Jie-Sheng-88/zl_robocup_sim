#!/usr/bin/env bash
# Build the robocup_sim workspace.
#
# Dependencies: ROS 2 Humble + rmw_cyclonedds_cpp + domain_bridge + MuJoCo/GLFW (bundled in the repo).
# Note: install/ embeds absolute paths and cannot be copied across machines; build separately on each device under this repo path.
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
cd "$ROOT"

if [ ! -f /opt/ros/humble/setup.bash ]; then
  echo "[ERR] 未找到 /opt/ros/humble/setup.bash" >&2
  exit 1
fi

# ROS's setup.bash references undefined variables, so turn off -u first
set +u
source /opt/ros/humble/setup.bash
set -u

# Both ZL_ROOT and the legacy name ZL_ROBOT_ROOT can point to a zl_robot workspace; when unset, this repo's
# frozen interface packages in src/third_party/zl_interfaces are used, so it builds fully standalone.
ZL_ROOT="${ZL_ROOT:-${ZL_ROBOT_ROOT:-}}"
if [ -n "$ZL_ROOT" ] && [ -f "$ZL_ROOT/install/setup.bash" ]; then
  echo "[INFO] 额外 source zl_robot: $ZL_ROOT/install/setup.bash" >&2
  set +u
  source "$ZL_ROOT/install/setup.bash"
  set -u
fi

exec colcon build --symlink-install \
  --cmake-args -DCMAKE_BUILD_TYPE=Release "$@"
