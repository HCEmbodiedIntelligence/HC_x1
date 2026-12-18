#!/usr/bin/env bash
set -euo pipefail

PROJECT_ROOT="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
if [[ "${HC_X1_INTERNAL_DAEMON_WORKER:-0}" == "1" ]]; then
  _LOCK_FD="${HC_X1_INTERNAL_LOCK_FD}"
  _READY_FD="${HC_X1_INTERNAL_READY_FD}"
  unset HC_X1_INTERNAL_DAEMON_WORKER HC_X1_INTERNAL_LOCK_FD HC_X1_INTERNAL_READY_FD
  _SUP_PID=""
  _forward_stop() {
    [[ -n "${_SUP_PID}" ]] && kill -TERM "${_SUP_PID}" 2>/dev/null || true
  }
  trap _forward_stop HUP INT TERM
  PYTHONPATH="${PROJECT_ROOT}${PYTHONPATH:+:${PYTHONPATH}}" \
    /usr/bin/python3 -u -m hc_x1.supervisor _worker_from_env \
    --launcher-pid "$$" --lock-fd "${_LOCK_FD}" --ready-fd "${_READY_FD}" &
  _SUP_PID=$!
  eval "exec ${_LOCK_FD}>&- ${_READY_FD}>&-"
  set +e
  while wait "${_SUP_PID}" 2>/dev/null; _rc=$?; kill -0 "${_SUP_PID}" 2>/dev/null; do :; done
  exit "${_rc}"
fi
if [[ "${1:-}" == "-h" || "${1:-}" == "--help" ]]; then
  echo "用法: $0 [设备:=false] [设备_control:=false] [--no-*] [--daemon|--foreground] [launch 参数]"
  echo "控制开关: arms_control、left_arm_control、right_arm_control、waist_control、chassis_control、hands_control"
  echo "设备开关: arms、waist、chassis、hands、camera、head_camera、wrist_cameras、gpio_estop"
  echo "日常运维建议使用 ./hc_x1_ctl.sh <start|stop|status|logs|restart-cameras|check>"
  echo "只负责 X1/X1L 硬件和 /action、/observation、/control、/status 标准接口；不启动 HC Teleop 中间件或逆解。"
  exit 0
fi

LOG_DIR="${HC_X1_LOG_DIR:-${PROJECT_ROOT}/runtime/session_$(date +'%Y%m%d_%H%M%S')}"
export HC_X1_LOG_DIR="${LOG_DIR}"
LOCK_FILE="${HC_X1_LOCK_FILE:-/tmp/hc_x1_hardware.lock}"
exec 9>"${LOCK_FILE}"
if ! flock -n 9; then
  echo "[HC_X1 ERR] 已有一个 HC_X1 硬件启动器在运行。" >&2
  exit 2
fi

log() { echo -e "\033[1;34m[${HC_X1_TAG:-HC_X1L}]\033[0m $*"; }
err() { echo -e "\033[1;31m[${HC_X1_TAG:-HC_X1L} ERR]\033[0m $*" >&2; }

if [[ ! -f "${PROJECT_ROOT}/install/setup.bash" ]]; then
  err "尚未构建，请先执行 ${PROJECT_ROOT}/build.sh"
  exit 2
fi

# Reap any stale supervised session groups recorded in manifest.json by verified ProcIdentity before pgrep checks.
PYTHONPATH="${PROJECT_ROOT}${PYTHONPATH:+:${PYTHONPATH}}" \
  /usr/bin/python3 -m hc_x1.supervisor reconcile --project-root "${PROJECT_ROOT}" 9>&- || true

if pgrep -f "hc_tj_marvin_bridge_node|run_x1l_all.sh|run_hc_tj_all.sh" >/dev/null 2>&1; then
  err "检测到旧 X1/X1L 硬件驱动仍在运行；请先停止旧进程，避免重复控制真机。"
  exit 2
fi

SUPERVISOR_MODE="${HC_X1_SUPERVISOR_MODE:-foreground}"
HARDWARE_CFG=""
ENABLE_ARMS=true
ARMS_CONTROL=true
LEFT_ARM_CONTROL=true
RIGHT_ARM_CONTROL=true
ENABLE_WAIST=true
WAIST_CONTROL=true
ENABLE_CHASSIS=true
CHASSIS_CONTROL=true
ENABLE_HANDS=true
HANDS_CONTROL=true
ENABLE_CAMERA=true
ENABLE_HEAD_CAMERA=true
ENABLE_WRIST_CAMERAS=true
ENABLE_D405=false
D405_LEFT_ENABLED=true
D405_RIGHT_ENABLED=true
ENABLE_GPIO_ESTOP=false
EXTRA_UPPER_ARGS=()

USER_DISPLAY_ARGS=()
for _uarg in "$@"; do
  case "${_uarg,,}" in
    --daemon|--foreground) ;;
    *) USER_DISPLAY_ARGS+=("--user-arg=${_uarg}") ;;
  esac
done

_parse_bool() {
  case "${1,,}" in
    true|1|yes|on) echo "true" ;;
    false|0|no|off) echo "false" ;;
    *) return 1 ;;
  esac
}

for arg in "$@"; do
  case "${arg,,}" in
    --daemon) SUPERVISOR_MODE="daemon" ;;
    --foreground) SUPERVISOR_MODE="foreground" ;;
    --profile=*|profile:=*) export HC_X1_PROFILE="${arg#*=}" ;;
    hardware_config:=*) HARDWARE_CFG="${arg#*=}" ;;
    --no-arms) ENABLE_ARMS=false ;;
    arms:=*) ENABLE_ARMS="$(_parse_bool "${arg#*=}")" || { err "无效参数: ${arg}"; exit 2; } ;;
    arms_control:=*) ARMS_CONTROL="$(_parse_bool "${arg#*=}")" || { err "无效参数: ${arg}"; exit 2; } ;;
    left_arm_control:=*) LEFT_ARM_CONTROL="$(_parse_bool "${arg#*=}")" || { err "无效参数: ${arg}"; exit 2; } ;;
    right_arm_control:=*) RIGHT_ARM_CONTROL="$(_parse_bool "${arg#*=}")" || { err "无效参数: ${arg}"; exit 2; } ;;
    --no-waist) ENABLE_WAIST=false ;;
    waist:=*) ENABLE_WAIST="$(_parse_bool "${arg#*=}")" || { err "无效参数: ${arg}"; exit 2; } ;;
    waist_control:=*) WAIST_CONTROL="$(_parse_bool "${arg#*=}")" || { err "无效参数: ${arg}"; exit 2; } ;;
    --no-chassis) ENABLE_CHASSIS=false ;;
    chassis:=*) ENABLE_CHASSIS="$(_parse_bool "${arg#*=}")" || { err "无效参数: ${arg}"; exit 2; } ;;
    chassis_control:=*) CHASSIS_CONTROL="$(_parse_bool "${arg#*=}")" || { err "无效参数: ${arg}"; exit 2; } ;;
    --no-camera) ENABLE_CAMERA=false ;;
    camera:=*) ENABLE_CAMERA="$(_parse_bool "${arg#*=}")" || { err "无效参数: ${arg}"; exit 2; } ;;
    --no-head-camera|--no-head_camera) ENABLE_HEAD_CAMERA=false ;;
    head_camera:=*) ENABLE_HEAD_CAMERA="$(_parse_bool "${arg#*=}")" || { err "无效参数: ${arg}"; exit 2; } ;;
    --no-wrist-cameras|--no-wrist_cameras) ENABLE_WRIST_CAMERAS=false ;;
    wrist_cameras:=*) ENABLE_WRIST_CAMERAS="$(_parse_bool "${arg#*=}")" || { err "无效参数: ${arg}"; exit 2; } ;;
    --no-hands) ENABLE_HANDS=false ;;
    hands:=*) ENABLE_HANDS="$(_parse_bool "${arg#*=}")" || { err "无效参数: ${arg}"; exit 2; } ;;
    hands_control:=*) HANDS_CONTROL="$(_parse_bool "${arg#*=}")" || { err "无效参数: ${arg}"; exit 2; } ;;
    --no-d405) ENABLE_D405=false ;;
    d405:=*) ENABLE_D405="$(_parse_bool "${arg#*=}")" || { err "无效参数: ${arg}"; exit 2; } ;;
    --no-d405-left) D405_LEFT_ENABLED=false ;;
    --no-d405-right) D405_RIGHT_ENABLED=false ;;
    --no-gpio-estop) ENABLE_GPIO_ESTOP=false ;;
    gpio_estop:=*) ENABLE_GPIO_ESTOP="$(_parse_bool "${arg#*=}")" || { err "无效参数: ${arg}"; exit 2; } ;;
    *) EXTRA_UPPER_ARGS+=("$arg") ;;
  esac
done

if [[ "${ENABLE_HANDS}" == true ]] && pgrep -f "omnihand_o10_rs485_bridge_node|run_omnihand_rs485.sh" >/dev/null 2>&1; then
  err "检测到旧灵巧手驱动 (omnihand_o10_rs485_bridge_node) 仍在运行；请先停止旧进程，避免串口冲突或 FastDDS 配置不一致。"
  exit 2
fi

mkdir -p "${LOG_DIR}/drivers"
source "${PROJECT_ROOT}/scripts/x1l_ros_env.sh"
hc_x1l_configure_control_env "${ENABLE_CAMERA}"

if [[ -z "${HARDWARE_CFG}" ]]; then
  if [[ "${HC_X1_PROFILE}" == "x1" ]]; then
    HARDWARE_CFG="${PROJECT_ROOT}/install/hc_tj_marvin_bridge_cpp/share/hc_tj_marvin_bridge_cpp/config/hardware.yaml"
  else
    HARDWARE_CFG="${PROJECT_ROOT}/install/hc_tj_marvin_bridge_cpp/share/hc_tj_marvin_bridge_cpp/config/hardware_x1l.yaml"
  fi
fi

if [[ "${HC_X1_PROFILE}" == "x1" ]]; then
  DEFAULT_SHM_PROFILE="${HOME}/shm_profile.xml"
  if [[ -z "${FASTRTPS_DEFAULT_PROFILES_FILE:-}" || "${FASTRTPS_DEFAULT_PROFILES_FILE}" == "${DEFAULT_SHM_PROFILE}" ]]; then
    if [[ -f "${PROJECT_ROOT}/scripts/robot_dds_profile.py" ]]; then
      if ROBOT_DDS_ENV="$(/usr/bin/python3 "${PROJECT_ROOT}/scripts/robot_dds_profile.py" ensure --output "${DEFAULT_SHM_PROFILE}" --shell 9>&- 2>&1)"; then
        eval "${ROBOT_DDS_ENV}"
        log "FastDDS=${HC_ROBOT_DDS_PROFILE} (wired=${HC_ROBOT_WIRED_IP}/${HC_ROBOT_WIRED_IFACE}, internal=${HC_ROBOT_INTERNAL_IP})"
      else
        log "警告: 动态刷新 ${DEFAULT_SHM_PROFILE} 失败，保留现有配置: ${ROBOT_DDS_ENV}"
      fi
    fi
    if [[ -f "${DEFAULT_SHM_PROFILE}" ]]; then
      export FASTRTPS_DEFAULT_PROFILES_FILE="${DEFAULT_SHM_PROFILE}"
      export FASTDDS_DEFAULT_PROFILES_FILE="${DEFAULT_SHM_PROFILE}"
    fi
  fi
  if [[ -z "${HC_X1_HEAD_CAMERA_DDS_PROFILE:-}" && -n "${FASTRTPS_DEFAULT_PROFILES_FILE:-}" && -f "${FASTRTPS_DEFAULT_PROFILES_FILE}" ]]; then
    export HC_X1_HEAD_CAMERA_DDS_PROFILE="${FASTRTPS_DEFAULT_PROFILES_FILE}"
  fi
  if [[ "${ENABLE_D405}" == true && "${ENABLE_CAMERA}" == true ]] && ! lsusb 2>/dev/null | grep -qiE "RealSense|Intel Corp"; then
    log "未检测到 Intel RealSense D405，自动关闭 D405"
    ENABLE_D405=false
  fi
else
  export HC_X1L_CYCLONEDDS_URI="${HC_X1L_CYCLONEDDS_URI:-file://${PROJECT_ROOT}/src/hc_tj/hc_tj_camera_bridge/config/cyclonedds_domain21.xml}"
fi

# Resolve the single smoothing configuration once before hardware preparation so driver and startup_check read identical YAML.
if ! selection="$(PYTHONPATH="${PROJECT_ROOT}" /usr/bin/python3 -m hc_x1.launch_config \
    "${HARDWARE_CFG}" "${LOG_DIR}" "${HC_X1_FORCE_PYTHON_SMOOTHER:-0}" 9>&-)"; then
  exit 2
fi
mapfile -t configs <<<"${selection}"
HARDWARE_CFG="${configs[0]}"
PYTHON_SMOOTHER_CFG="${configs[1]:-}"

export PYTHONUNBUFFERED=1
export RMW_FASTRTPS_PUBLICATION_MODE="${RMW_FASTRTPS_PUBLICATION_MODE:-ASYNCHRONOUS}"

# Clean abandoned FastDDS SHM port segments whose lock files have no active holder to avoid 330ms pthread_cond fallback.
/usr/bin/python3 - <<'PY' 9>&- 2>/dev/null || true
import fcntl, glob, os, re
for path in glob.glob("/dev/shm/fastrtps_port[0-9]*"):
    m = re.fullmatch(r"/dev/shm/(fastrtps_port\d+)", path)
    if not m:
        continue
    base = m.group(1)
    el = f"/dev/shm/{base}_el"
    sl = f"/dev/shm/{base}_sl"
    in_use = False
    for lk_path in (el, sl):
        if not os.path.exists(lk_path):
            continue
        try:
            fd = os.open(lk_path, os.O_RDWR)
            try:
                fcntl.flock(fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
                fcntl.flock(fd, fcntl.LOCK_UN)
            except BlockingIOError:
                in_use = True
            finally:
                os.close(fd)
        except OSError:
            in_use = True
    if not in_use:
        for victim in (path, el, sl):
            try:
                os.unlink(victim)
            except OSError:
                pass
PY

export PYTHONPATH="${PROJECT_ROOT}${PYTHONPATH:+:${PYTHONPATH}}"
export MARVIN_SDK_PATH="${MARVIN_SDK_PATH:-${PROJECT_ROOT}/vendor/marvin}"
if [[ "${HC_X1_PROFILE}" == "x1" ]]; then
  export MARVIN_CONTRL_SDK_SUBDIR="${MARVIN_CONTRL_SDK_SUBDIR:-contrlSDK}"
else
  export MARVIN_CONTRL_SDK_SUBDIR="${MARVIN_CONTRL_SDK_SUBDIR:-contrlSDK100343}"
fi
export OMNIHAND_SDK_ROOT="${OMNIHAND_SDK_ROOT:-${PROJECT_ROOT}/vendor/omnihand}"
export ANGSTRONG_SDK_LIBRARY="${ANGSTRONG_SDK_LIBRARY:-${PROJECT_ROOT}/vendor/angstrong}"
export BERXEL_SDK_LIBRARY="${BERXEL_SDK_LIBRARY:-${PROJECT_ROOT}/vendor/berxel}"
export HC_X1_CAMERA_CONFIG_DIR="${HC_X1_CAMERA_CONFIG_DIR:-${PROJECT_ROOT}/config/camera}"

set +u
source /opt/ros/humble/setup.bash
source "${PROJECT_ROOT}/install/setup.bash"
set -u

if [[ "${ENABLE_HANDS}" == true ]]; then
  log "在前台完成 OmniHand UART 权限与 pinmux 检查..."
  bash "${PROJECT_ROOT}/src/omnihand_o10_rs485_bridge/run_omnihand_rs485.sh" \
    --prepare-only 9>&-
  export RS485_HAND_SKIP_UART_CONFIG=true
fi

NORMALIZED_ARGS=(
  "arms:=${ENABLE_ARMS}"
  "arms_control:=${ARMS_CONTROL}"
  "left_arm_control:=${LEFT_ARM_CONTROL}"
  "right_arm_control:=${RIGHT_ARM_CONTROL}"
  "waist:=${ENABLE_WAIST}"
  "waist_control:=${WAIST_CONTROL}"
  "${EXTRA_UPPER_ARGS[@]}"
)

log "PROFILE=${HC_X1_PROFILE}, ROS_DOMAIN_ID=${ROS_DOMAIN_ID}, RMW=${RMW_IMPLEMENTATION}, MARVIN_SDK=${MARVIN_CONTRL_SDK_SUBDIR}"
log "日志目录: ${LOG_DIR}"

_SHARED_COMMON_ENV=""
for _cand_env in \
  "${PROJECT_ROOT}/../HC-teleop-robotic/tools/runtime/common_env.sh" \
  "${HOME}/HC-teleop-robotic/tools/runtime/common_env.sh"; do
  if [[ -f "${_cand_env}" ]]; then
    _SHARED_COMMON_ENV="${_cand_env}"
    break
  fi
done

if [[ -n "${_SHARED_COMMON_ENV}" ]]; then
  # shellcheck disable=SC1090
  source "${_SHARED_COMMON_ENV}"
  hc_load_cpu_topology "${PROJECT_ROOT}"
else
  for _topo_f in "${HC_CPU_TOPOLOGY_FILE:-}" "/etc/hc-robot/cpu_topology.env" "${HOME}/.config/hc-robot/cpu_topology.env"; do
    if [[ -n "${_topo_f}" && -f "${_topo_f}" ]]; then
      # shellcheck disable=SC1090
      source "${_topo_f}"
      export HC_CPU_TOPOLOGY_RESOLVED="${_topo_f}"
      break
    fi
  done
  if pgrep -f "[j]oint_driver_redis|(^|/)[t]est_redis([[:space:]]|$)" >/dev/null 2>&1; then
    export HC_MARVIN_RT_CPU="${HC_MARVIN_RT_CPU:-${HC_X1L_MARVIN_RT_CPU:-4}}"
    export HC_X1_SUPPORT_CPUS="${HC_X1_SUPPORT_CPUS:-${HC_SUPPORT_CPUS:-${HC_X1L_SUPPORT_CPUS:-5-6}}}"
  else
    export HC_MARVIN_RT_CPU="${HC_MARVIN_RT_CPU:-${HC_STD_MARVIN_RT_CPU:-1}}"
    export HC_X1_SUPPORT_CPUS="${HC_X1_SUPPORT_CPUS:-${HC_SUPPORT_CPUS:-${HC_STD_SUPPORT_CPUS:-4-6}}}"
  fi
  export HC_SUPPORT_CPUS="${HC_X1_SUPPORT_CPUS}"
  export HC_X1_MEDIA_CPUS="${HC_X1_MEDIA_CPUS:-${HC_MEDIA_CPUS:-8-11}}"
  export HC_X1_CAMERA_NICE="${HC_X1_CAMERA_NICE:-${HC_CAMERA_NICE:--3}}"
  export HC_MARVIN_NICE="${HC_MARVIN_NICE:--15}"
  if command -v taskset >/dev/null 2>&1 && [[ "$(nproc --all 2>/dev/null || echo 1)" -ge "${HC_TOPOLOGY_MIN_CORES:-12}" ]]; then
    export HC_TOPOLOGY_ACTIVE=1
  else
    export HC_TOPOLOGY_ACTIVE=0
  fi
fi

if [[ "${HC_TOPOLOGY_ACTIVE:-0}" == "1" ]]; then
  [[ "${HC_X1_SUPPORT_CPUS}" != "off" ]] && taskset -pc "${HC_X1_SUPPORT_CPUS}" "$$" >/dev/null 2>&1 || true
  log "启用 12 核分区绑核 (${HC_CPU_TOPOLOGY_RESOLVED:-builtin}): Marvin 100Hz 主线程->CPU ${HC_MARVIN_RT_CPU}, 驱动支撑->CPU ${HC_X1_SUPPORT_CPUS}, 相机压缩/转发->CPU ${HC_X1_MEDIA_CPUS}"
fi

if [[ -z "${PYTHON_SMOOTHER_CFG}" ]]; then
  log "已由 hc_tj_marvin_bridge_cpp 内置 C++ 100 Hz 实时环直接接管 /action/joint_states 平滑（跳过独立 Python smoother 进程）"
else
  log "启动 100 Hz Python 关节命令平滑节点，配置 ${PYTHON_SMOOTHER_CFG} ..."
fi

if [[ "${ENABLE_CAMERA}" == true ]]; then
  if command -v systemctl >/dev/null 2>&1 && ! systemctl is-active --quiet watchdog-camera-driver.service; then
    if [[ "${HC_X1_PROFILE}" == "x1" ]]; then
      log "警告: watchdog-camera-driver.service 未运行，Domain ${ROS_DOMAIN_ID} 相机图像可能缺失"
    else
      log "警告: watchdog-camera-driver.service 未运行，Domain ${HC_X1L_CAMERA_DOMAIN_ID} 相机图像可能缺失"
    fi
  fi
fi

UPPER_ARG_FLAGS=(--upper-body-arg "hardware_config:=${HARDWARE_CFG}")
for arg in "${NORMALIZED_ARGS[@]}"; do
  UPPER_ARG_FLAGS+=(--upper-body-arg "${arg}")
done

SUP_RUN_CMD=(
  /usr/bin/python3 -u -m hc_x1.supervisor run
  --mode "${SUPERVISOR_MODE}"
  --robot-profile "${HC_X1_PROFILE}"
  "${USER_DISPLAY_ARGS[@]}"
  --lock-fd 9
  --lock-file "${LOCK_FILE}"
  --project-root "${PROJECT_ROOT}"
  --log-dir "${LOG_DIR}"
  --hardware-config "${HARDWARE_CFG}"
  --smoother-script "${PROJECT_ROOT}/hc_x1/joint_command_smoother.py"
  --config "${PYTHON_SMOOTHER_CFG}"
  --relay-script "${PROJECT_ROOT}/hc_x1/camera_domain_relay.py"
  --upper-body-script "${PROJECT_ROOT}/src/hc_tj/run_hc_tj.sh"
  "${UPPER_ARG_FLAGS[@]}"
  --enable-chassis "${ENABLE_CHASSIS}"
  --chassis-control "${CHASSIS_CONTROL}"
  --enable-hands "${ENABLE_HANDS}"
  --hands-control "${HANDS_CONTROL}"
  --enable-camera "${ENABLE_CAMERA}"
  --enable-head-camera "${ENABLE_HEAD_CAMERA}"
  --enable-wrist-cameras "${ENABLE_WRIST_CAMERAS}"
  --enable-d405 "${ENABLE_D405}"
  --d405-left "${D405_LEFT_ENABLED}"
  --d405-right "${D405_RIGHT_ENABLED}"
  --enable-gpio-estop "${ENABLE_GPIO_ESTOP}"
)

if [[ "${SUPERVISOR_MODE}" == "daemon" ]]; then
  exec "${SUP_RUN_CMD[@]}"
fi

_SUP_PID=""
_forward_stop() {
  [[ -n "${_SUP_PID}" ]] && kill -TERM "${_SUP_PID}" 2>/dev/null || true
}
trap _forward_stop HUP INT TERM
"${SUP_RUN_CMD[@]}" --launcher-pid "$$" &
_SUP_PID=$!
exec 9>&-
set +e
while wait "${_SUP_PID}" 2>/dev/null; _rc=$?; kill -0 "${_SUP_PID}" 2>/dev/null; do :; done
exit "${_rc}"
