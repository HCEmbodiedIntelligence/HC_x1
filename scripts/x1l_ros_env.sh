#!/usr/bin/env bash
# X1L 主控域供硬件入口和只读检查共用。相机进程在各自子 Shell 中单独配置。
hc_x1l_configure_control_env() {
  local domain="${HC_X1_ROS_DOMAIN_ID:-0}"
  local rmw="${HC_X1_RMW_IMPLEMENTATION:-rmw_fastrtps_cpp}"
  if [[ ! "${domain}" =~ ^[0-9]{1,3}$ ]] || ((10#${domain} > 232)); then
    echo "[HC_X1L] 无效的 HC_X1_ROS_DOMAIN_ID=${domain}，应为 0–232" >&2
    return 2
  fi
  if [[ -z "${HC_X1_ROS_DOMAIN_ID:-}" && -n "${ROS_DOMAIN_ID:-}" && "${ROS_DOMAIN_ID}" != "${domain}" ]]; then
    echo "[HC_X1L] 忽略当前 Shell 继承的 ROS_DOMAIN_ID=${ROS_DOMAIN_ID}，如需覆盖请设置 HC_X1_ROS_DOMAIN_ID" >&2
  fi
  if [[ -z "${HC_X1_RMW_IMPLEMENTATION:-}" && -n "${RMW_IMPLEMENTATION:-}" && "${RMW_IMPLEMENTATION}" != "${rmw}" ]]; then
    echo "[HC_X1L] 忽略当前 Shell 继承的 RMW_IMPLEMENTATION=${RMW_IMPLEMENTATION}，如需覆盖请设置 HC_X1_RMW_IMPLEMENTATION" >&2
  fi
  export ROS_DOMAIN_ID="$((10#${domain}))"
  if [[ "${1:-false}" == true ]]; then
    local camera="${HC_X1L_CAMERA_DOMAIN_ID:-21}"
    if [[ ! "${camera}" =~ ^[0-9]{1,3}$ ]] || ((10#${camera} > 232)); then
      echo "[HC_X1L] 无效的 HC_X1L_CAMERA_DOMAIN_ID=${camera}，应为 0–232" >&2
      return 2
    fi
    export HC_X1L_CAMERA_DOMAIN_ID="$((10#${camera}))"
    if [[ "${ROS_DOMAIN_ID}" == "${HC_X1L_CAMERA_DOMAIN_ID}" ]]; then
      echo "[HC_X1L] 主控域 ROS_DOMAIN_ID (${ROS_DOMAIN_ID}) 不能与相机域 HC_X1L_CAMERA_DOMAIN_ID (${HC_X1L_CAMERA_DOMAIN_ID}) 相同；请更换 HC_X1_ROS_DOMAIN_ID 或关闭相机 (--no-camera)。" >&2
      return 2
    fi
  fi
  export ROS_LOCALHOST_ONLY="${ROS_LOCALHOST_ONLY:-0}"
  export RMW_IMPLEMENTATION="${rmw}"
  if [[ "${rmw}" != "rmw_cyclonedds_cpp" ]]; then
    unset CYCLONEDDS_URI
  fi

  local profile="${FASTRTPS_DEFAULT_PROFILES_FILE:-${FASTDDS_DEFAULT_PROFILES_FILE:-}}"
  if [[ -z "${profile}" && -f "${HOME}/shm_profile.xml" ]]; then
    profile="${HOME}/shm_profile.xml"
  fi
  if [[ -n "${profile}" ]]; then
    export FASTRTPS_DEFAULT_PROFILES_FILE="${FASTRTPS_DEFAULT_PROFILES_FILE:-${profile}}"
    export FASTDDS_DEFAULT_PROFILES_FILE="${FASTDDS_DEFAULT_PROFILES_FILE:-${profile}}"
  fi
}
