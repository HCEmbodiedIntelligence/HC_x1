#!/usr/bin/env bash
set -euo pipefail

PROJECT_ROOT="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
ARCH="$(uname -m)"

if [[ "${ARCH}" != "aarch64" && "${HC_X1_ALLOW_CROSS_BUILD:-0}" != "1" ]]; then
  echo "[HC_X1 ERR] 厂商 SDK 是 aarch64 版本，当前架构为 ${ARCH}。" >&2
  echo "请在 X1/X1L Jetson 上构建；仅做交叉构建检查时可设置 HC_X1_ALLOW_CROSS_BUILD=1。" >&2
  exit 2
fi
if [[ ! -f /opt/ros/humble/setup.bash ]]; then
  echo "[HC_X1 ERR] 未找到 ROS 2 Humble: /opt/ros/humble/setup.bash" >&2
  exit 2
fi

set +u
source /opt/ros/humble/setup.bash
set -u

source "${PROJECT_ROOT}/scripts/x1l_ros_env.sh"
hc_x1_resolve_profile

export MARVIN_SDK_PATH="${MARVIN_SDK_PATH:-${PROJECT_ROOT}/vendor/marvin}"
if [[ "${HC_X1_PROFILE}" == "x1" ]]; then
  export MARVIN_CONTRL_SDK_SUBDIR="${MARVIN_CONTRL_SDK_SUBDIR:-contrlSDK}"
else
  export MARVIN_CONTRL_SDK_SUBDIR="${MARVIN_CONTRL_SDK_SUBDIR:-contrlSDK100343}"
fi
export OMNIHAND_SDK_ROOT="${OMNIHAND_SDK_ROOT:-${PROJECT_ROOT}/vendor/omnihand}"
export ANGSTRONG_SDK_LIBRARY="${ANGSTRONG_SDK_LIBRARY:-${PROJECT_ROOT}/vendor/angstrong}"
export BERXEL_SDK_LIBRARY="${BERXEL_SDK_LIBRARY:-${PROJECT_ROOT}/vendor/berxel}"

echo "[${HC_X1_TAG}] 构建 profile=${HC_X1_PROFILE}, MARVIN_CONTRL_SDK_SUBDIR=${MARVIN_CONTRL_SDK_SUBDIR}"
cd "${PROJECT_ROOT}"
# Camera conversion and compression are in the realtime path.  Keep production
# builds optimized unless the caller explicitly supplies another build type.
CMAKE_BUILD_TYPE="${HC_X1_CMAKE_BUILD_TYPE:-Release}"
colcon build --symlink-install "$@" --cmake-args \
  "-DCMAKE_BUILD_TYPE=${CMAKE_BUILD_TYPE}" \
  "-DMARVIN_CONTRL_SDK_SUBDIR=${MARVIN_CONTRL_SDK_SUBDIR}"
