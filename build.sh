#!/usr/bin/env bash
set -eo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
GO2_FOLLOW_WS="${GO2_FOLLOW_WS:-${SCRIPT_DIR}}"
GO2_FOLLOW_WS="$(cd "${GO2_FOLLOW_WS}" && pwd)"
SDK_PATH="${GO2_FOLLOW_WS}/third_party/unitree_sdk2_python"

# 仅使用本仓库 overlay，不链接外部 unitree_ros2 / GO2_RTABNAV2
unset AMENT_PREFIX_PATH
unset CMAKE_PREFIX_PATH

source /opt/ros/foxy/setup.bash

if [[ -f "${HOME}/cyclonedds_ws/install/setup.bash" ]]; then
  # shellcheck disable=SC1091
  source "${HOME}/cyclonedds_ws/install/setup.bash"
  export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
  export CYCLONEDDS_URI="${HOME}/cyclonedds_ws/cyclonedds.xml"
fi

export GO2_FOLLOW_WS
export UNITREE_SDK2_PYTHON_PATH="${SDK_PATH}"

[[ -d "${SDK_PATH}/unitree_sdk2py" ]] || {
  echo "build.sh: missing vendored SDK at ${SDK_PATH}" >&2
  exit 1
}

cd "${GO2_FOLLOW_WS}"
colcon build --allow-overriding go2_cmd_processor "$@"