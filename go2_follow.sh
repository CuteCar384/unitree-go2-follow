#!/usr/bin/env bash
# GO2 雷达跟随一键启动（感知 + 跟随 + SDK + Web）
#
# Usage:
#   ./go2_follow.sh                  # 默认启动（Web 0.0.0.0:8080，跟随逻辑开，运动默认关）
#   ./go2_follow.sh --moving         # 启动并允许立即运动
#   ./go2_follow.sh --no-web         # 不启 Web 界面
#   ./go2_follow.sh --build          # 先编译再启动
#   ./go2_follow.sh --help
#
# 可选环境变量:
#   GO2_FOLLOW_WS=~/go2_follow_ws
#   GO2_FOLLOW_CLOUD_IN=/utlidar/cloud_base
#   GO2_FOLLOW_BIND_HOST=0.0.0.0
#
# Web 控制: http://<机器狗IP>:8080
# 命令行设目标: ros2 run go2_follow set_follow_target 0.6 0.0 --start

set -eo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
GO2_FOLLOW_WS="${GO2_FOLLOW_WS:-${SCRIPT_DIR}}"
GO2_FOLLOW_WS="$(cd "${GO2_FOLLOW_WS}" && pwd)"

CLOUD_IN="${GO2_FOLLOW_CLOUD_IN:-/utlidar/cloud_deskewed}"
BIND_HOST="${GO2_FOLLOW_BIND_HOST:-0.0.0.0}"
ACTIVE="true"
MOVING_ENABLED="false"
ENABLE_WEB="true"
USE_SDK_BRIDGE="true"
USE_SPORT_CTRL="false"
DO_BUILD="false"

usage() {
  sed -n '2,17p' "$0" | sed 's/^# \{0,1\}//'
}

die() {
  echo "go2_follow.sh: $*" >&2
  exit 1
}

log() {
  echo "go2_follow.sh: $*"
}

# 启动前彻底清理上次残留（进程 + 端口）
kill_stale_processes() {
  log "cleaning up leftover go2_follow processes..."

  local patterns=(
    'ros2 launch go2_follow'
    'go2_follow.launch.py'
    'cloud_accumulation'
    'pointcloud_to_laserscan_node'
    '/go2_follow/lib/go2_follow/follow_node'
    '/go2_follow/lib/go2_follow/sdk_bridge'
    '/go2_follow/lib/go2_follow/web_server'
    '/go2_follow/lib/go2_follow/cloud_accumulation'
    'go2_sdk_bridge'
    'go2_follow_web'
    'sport_ctrl'
    'go2_cmd_processor'
  )

  local sig
  for sig in TERM KILL; do
    for pat in "${patterns[@]}"; do
      pkill "-${sig}" -f "${pat}" 2>/dev/null || true
    done
    if command -v fuser >/dev/null 2>&1; then
      fuser "-${sig}" -k 8080/tcp 8890/tcp 2>/dev/null || true
    fi
    sleep 0.4
  done

  local remain
  remain="$(pgrep -af 'go2_follow|cloud_accumulation|pointcloud_to_laserscan|sdk_bridge|web_server|sport_ctrl' 2>/dev/null | grep -v 'go2_follow.sh' || true)"
  if [[ -n "${remain}" ]]; then
    log "warning: some processes may still be running:"
    echo "${remain}" >&2
  else
    log "cleanup done"
  fi
}

local_ip() {
  python3 - <<'PY' 2>/dev/null || hostname -I 2>/dev/null | awk '{print $1}'
import socket
s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
try:
    s.connect(('8.8.8.8', 80))
    print(s.getsockname()[0])
finally:
    s.close()
PY
}

while [[ $# -gt 0 ]]; do
  case "$1" in
    --moving)
      MOVING_ENABLED="true"
      shift
      ;;
    --no-web)
      ENABLE_WEB="false"
      shift
      ;;
    --no-sdk)
      USE_SDK_BRIDGE="false"
      USE_SPORT_CTRL="true"
      shift
      ;;
    --sport-ctrl)
      USE_SDK_BRIDGE="false"
      USE_SPORT_CTRL="true"
      shift
      ;;
    --inactive)
      ACTIVE="false"
      shift
      ;;
    --cloud-in)
      [[ $# -ge 2 ]] || die "--cloud-in requires a topic name"
      CLOUD_IN="$2"
      shift 2
      ;;
    --bind-host)
      [[ $# -ge 2 ]] || die "--bind-host requires an address"
      BIND_HOST="$2"
      shift 2
      ;;
    --build)
      DO_BUILD="true"
      shift
      ;;
    -h|--help)
      usage
      exit 0
      ;;
    *)
      die "unknown option: $1 (try --help)"
      ;;
  esac
done

source_ros() {
  unset AMENT_PREFIX_PATH
  unset CMAKE_PREFIX_PATH

  if [[ -f /opt/ros/foxy/setup.bash ]]; then
    # shellcheck disable=SC1091
    source /opt/ros/foxy/setup.bash
  else
    die "ROS Foxy not found at /opt/ros/foxy/setup.bash"
  fi

  if [[ -f "${HOME}/cyclonedds_ws/install/setup.bash" ]]; then
    # shellcheck disable=SC1091
    source "${HOME}/cyclonedds_ws/install/setup.bash"
    export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
    export CYCLONEDDS_URI="${HOME}/cyclonedds_ws/cyclonedds.xml"
  fi
}

ensure_workspace() {
  local install_setup="${GO2_FOLLOW_WS}/install/setup.bash"
  if [[ "${DO_BUILD}" == "true" || ! -f "${install_setup}" ]]; then
    log "building workspace ${GO2_FOLLOW_WS}..."
    "${GO2_FOLLOW_WS}/build.sh"
  fi
  [[ -f "${install_setup}" ]] || die "missing ${install_setup}, run with --build"
  # shellcheck disable=SC1091
  source "${install_setup}"
}

ensure_sdk() {
  export UNITREE_SDK2_PYTHON_PATH="${GO2_FOLLOW_WS}/third_party/unitree_sdk2_python"
  if ! python3 -c "import unitree_sdk2py" 2>/dev/null; then
    die "cannot import unitree_sdk2py (run ./go2_follow.sh --build)"
  fi
}

main() {
  kill_stale_processes
  source_ros
  ensure_workspace
  ensure_sdk

  IP="$(local_ip)"
  log "ROS distro: foxy"
  log "workspace: ${GO2_FOLLOW_WS}"
  if [[ "${ENABLE_WEB}" == "true" ]]; then
    log "Web UI: http://${IP}:8080  (bind ${BIND_HOST})"
    log "WebSocket: ws://${IP}:8890"
  fi
  log "cloud_in=${CLOUD_IN}, moving_enabled=${MOVING_ENABLED}, sdk_bridge=${USE_SDK_BRIDGE}"
  log "launching go2_follow..."

  exec ros2 launch go2_follow go2_follow.launch.py \
    active:="${ACTIVE}" \
    moving_enabled:="${MOVING_ENABLED}" \
    cloud_in:="${CLOUD_IN}" \
    enable_web:="${ENABLE_WEB}" \
    bind_host:="${BIND_HOST}" \
    use_sdk_bridge:="${USE_SDK_BRIDGE}" \
    use_sport_ctrl:="${USE_SPORT_CTRL}"
}

main "$@"