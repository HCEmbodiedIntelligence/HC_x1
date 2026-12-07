#!/usr/bin/env bash
# hc_tj 相机：启动 camera_driver + 桥接到 io_teleop CompressedImage (MJPEG)

set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
TELEOP_WS="$(cd "${SCRIPT_DIR}/../.." && pwd)"
ANGSTRONG_SDK="${ANGSTRONG_SDK_LIBRARY:-${TELEOP_WS}/vendor/angstrong}"
BERXEL_SDK="${BERXEL_SDK_LIBRARY:-${TELEOP_WS}/vendor/berxel}"
if [[ -n "${HC_TJ_FASTDDS_PROFILE:-}" ]]; then
  FASTDDS_PROFILE="${HC_TJ_FASTDDS_PROFILE}"
elif [[ -n "${FASTRTPS_DEFAULT_PROFILES_FILE:-}" && -f "${FASTRTPS_DEFAULT_PROFILES_FILE}" ]]; then
  FASTDDS_PROFILE="${FASTRTPS_DEFAULT_PROFILES_FILE}"
elif [[ -f "${HOME}/shm_profile.xml" ]]; then
  FASTDDS_PROFILE="${HOME}/shm_profile.xml"
else
  FASTDDS_PROFILE="${SCRIPT_DIR}/hc_tj_camera_bridge/config/fastdds_camera_mtu_safe.xml"
fi

require_file() {
  if [[ ! -f "$1" ]]; then
    echo "[camera_bridge] 缺少文件: $1" >&2
    exit 1
  fi
}

require_file "/opt/ros/humble/setup.bash"
require_file "${ANGSTRONG_SDK}/libs/libAngstrongCameraSdk.so"
require_file "${BERXEL_SDK}/libs/libBerxelHawk.so"
require_file "${FASTDDS_PROFILE}"

if [[ ! -f "${TELEOP_WS}/install/setup.bash" ]]; then
  echo "[camera_bridge] 工作空间未编译，正在构建 hc_tj_camera_bridge..."
  set +u
  # shellcheck disable=SC1091
  source /opt/ros/humble/setup.bash
  set -u
  cd "${TELEOP_WS}"
  colcon build --packages-select hc_tj_camera_bridge
fi

require_file "${TELEOP_WS}/install/setup.bash"

set +u
# shellcheck disable=SC1091
source /opt/ros/humble/setup.bash
for extra_ws in \
  "${HOME}/Programs/ROSCommonInterface/install/setup.bash" \
  "${HOME}/Programs/ROS2_WS/install/setup.bash" \
  "${HOME}/Projects/ROS2_WS/install/setup.bash"; do
  if [[ -f "${extra_ws}" ]]; then
    # shellcheck disable=SC1090
    source "${extra_ws}"
    break
  fi
done
# shellcheck disable=SC1091
source "${TELEOP_WS}/install/setup.bash"
set -u

export ANGSTRONG_SDK_LIBRARY="${ANGSTRONG_SDK}"
export BERXEL_SDK_LIBRARY="${BERXEL_SDK}"
export LD_LIBRARY_PATH="${ANGSTRONG_SDK}/libs:${BERXEL_SDK}/libs:${LD_LIBRARY_PATH:-}"
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-13}"
export ROS_LOCALHOST_ONLY="${ROS_LOCALHOST_ONLY:-0}"
export RMW_IMPLEMENTATION="${RMW_IMPLEMENTATION:-rmw_fastrtps_cpp}"
export FASTRTPS_DEFAULT_PROFILES_FILE="${FASTDDS_PROFILE}"

echo "[camera_bridge] HC_X1 工作区: ${TELEOP_WS}"
echo "[camera_bridge] ROS_DOMAIN_ID=${ROS_DOMAIN_ID}, ROS_LOCALHOST_ONLY=${ROS_LOCALHOST_ONLY}"
echo "[camera_bridge] FastDDS 配置: ${FASTRTPS_DEFAULT_PROFILES_FILE}"
echo "[camera_bridge] 复用外部 camera_driver: /cameras/eye/color, /cameras/eye/depth"
echo "[camera_bridge] 直通输出: /observation/cameras/head/color/compressed, /observation/cameras/head/depth/compressed, /observation/cameras/head/calibration & extrinsics"
exec ros2 launch hc_tj_camera_bridge camera_bridge.launch.py "$@"
