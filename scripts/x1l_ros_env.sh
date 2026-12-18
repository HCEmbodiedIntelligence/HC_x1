#!/usr/bin/env bash
# 主控域供硬件入口和只读检查共用。X1L 相机进程在各自子 Shell 中单独配置。
hc_x1_resolve_profile() {
  local raw="${HC_X1_PROFILE:-}"
  if [[ -n "${raw}" ]]; then
    case "${raw,,}" in
      x1|x1l) HC_X1_PROFILE="${raw,,}" ;;
      *)
        echo "[HC_X1 ERR] 无效的 HC_X1_PROFILE=${raw}，仅支持 x1 或 x1l" >&2
        return 2
        ;;
    esac
  elif pgrep -f "[j]oint_driver_redis" >/dev/null 2>&1; then
    HC_X1_PROFILE="x1l"
  else
    HC_X1_PROFILE="x1"
  fi
  if [[ "${HC_X1_PROFILE}" == "x1" ]]; then
    export HC_X1_TAG="HC_X1"
  else
    export HC_X1_TAG="HC_X1L"
  fi
  export HC_X1_PROFILE
}

hc_x1l_configure_control_env() {
  hc_x1_resolve_profile || return $?
  local domain
  if [[ "${HC_X1_PROFILE}" == "x1" ]]; then
    if [[ -n "${HC_X1_ROS_DOMAIN_ID:-}" ]]; then
      domain="${HC_X1_ROS_DOMAIN_ID}"
    elif [[ -n "${ROS_DOMAIN_ID:-}" && "${RMW_IMPLEMENTATION:-}" != "rmw_cyclonedds_cpp" ]]; then
      domain="${ROS_DOMAIN_ID}"
    else
      domain="13"
    fi
  else
    domain="${HC_X1_ROS_DOMAIN_ID:-0}"
  fi
  local rmw="${HC_X1_RMW_IMPLEMENTATION:-rmw_fastrtps_cpp}"
  if [[ ! "${domain}" =~ ^[0-9]{1,3}$ ]] || ((10#${domain} > 232)); then
    echo "[${HC_X1_TAG}] 无效的 HC_X1_ROS_DOMAIN_ID=${domain}，应为 0–232" >&2
    return 2
  fi
  if [[ "${HC_X1_PROFILE}" == "x1l" && -z "${HC_X1_ROS_DOMAIN_ID:-}" && -n "${ROS_DOMAIN_ID:-}" && "${ROS_DOMAIN_ID}" != "${domain}" ]]; then
    echo "[${HC_X1_TAG}] 忽略当前 Shell 继承的 ROS_DOMAIN_ID=${ROS_DOMAIN_ID}，如需覆盖请设置 HC_X1_ROS_DOMAIN_ID" >&2
  fi
  if [[ -z "${HC_X1_RMW_IMPLEMENTATION:-}" && -n "${RMW_IMPLEMENTATION:-}" && "${RMW_IMPLEMENTATION}" != "${rmw}" ]]; then
    echo "[${HC_X1_TAG}] 忽略当前 Shell 继承的 RMW_IMPLEMENTATION=${RMW_IMPLEMENTATION}，如需覆盖请设置 HC_X1_RMW_IMPLEMENTATION" >&2
  fi
  export ROS_DOMAIN_ID="$((10#${domain}))"
  if [[ "${1:-false}" == true && "${HC_X1_PROFILE}" == "x1l" ]]; then
    local camera="${HC_X1L_CAMERA_DOMAIN_ID:-21}"
    if [[ ! "${camera}" =~ ^[0-9]{1,3}$ ]] || ((10#${camera} > 232)); then
      echo "[${HC_X1_TAG}] 无效的 HC_X1L_CAMERA_DOMAIN_ID=${camera}，应为 0–232" >&2
      return 2
    fi
    export HC_X1L_CAMERA_DOMAIN_ID="$((10#${camera}))"
    if [[ "${ROS_DOMAIN_ID}" == "${HC_X1L_CAMERA_DOMAIN_ID}" ]]; then
      echo "[${HC_X1_TAG}] 主控域 ROS_DOMAIN_ID (${ROS_DOMAIN_ID}) 不能与相机域 HC_X1L_CAMERA_DOMAIN_ID (${HC_X1L_CAMERA_DOMAIN_ID}) 相同；请更换 HC_X1_ROS_DOMAIN_ID 或关闭相机 (--no-camera)。" >&2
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
