#!/usr/bin/env bash
set -euo pipefail

PROJECT_ROOT="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
if [[ "${1:-}" == "-h" || "${1:-}" == "--help" ]]; then
  echo "用法: $0 [设备:=false] [设备_control:=false] [--no-*] [launch 参数]"
  echo "控制开关: arms_control、left_arm_control、right_arm_control、waist_control、chassis_control、hands_control"
  echo "设备开关: arms、waist、chassis、hands、camera、head_camera、wrist_cameras、gpio_estop"
  echo "只负责 X1L 硬件和 /action、/observation、/control、/status 标准接口；不启动 HC Teleop 中间件或逆解。"
  exit 0
fi

LOG_DIR="${HC_X1_LOG_DIR:-${PROJECT_ROOT}/runtime/session_$(date +'%Y%m%d_%H%M%S')}"
PIDS=()
_CLEANED=0
exec 9>/tmp/hc_x1_hardware.lock
if ! flock -n 9; then
  echo "[HC_X1L ERR] 已有一个 HC_X1 硬件启动器在运行。" >&2
  exit 2
fi

log() { echo -e "\033[1;34m[HC_X1L]\033[0m $*"; }
err() { echo -e "\033[1;31m[HC_X1L ERR]\033[0m $*" >&2; }

cleanup() {
  if [[ "${_CLEANED}" -eq 1 ]]; then return; fi
  _CLEANED=1
  log "正在停止 X1L 硬件驱动与标准接口节点..."
  local pid
  for pid in "${PIDS[@]}"; do
    kill -TERM "-${pid}" 2>/dev/null || kill -TERM "${pid}" 2>/dev/null || true
  done
  for _ in {1..40}; do
    local any_alive=0
    for pid in "${PIDS[@]}"; do
      if kill -0 "${pid}" 2>/dev/null; then
        any_alive=1
        break
      fi
    done
    [[ "${any_alive}" -eq 0 ]] && break
    sleep 0.1
  done
  for pid in "${PIDS[@]}"; do
    kill -KILL "-${pid}" 2>/dev/null || kill -KILL "${pid}" 2>/dev/null || true
    wait "${pid}" 2>/dev/null || true
  done
}
trap cleanup EXIT
trap 'exit 0' INT TERM

if [[ ! -f "${PROJECT_ROOT}/install/setup.bash" ]]; then
  err "尚未构建，请先执行 ${PROJECT_ROOT}/build.sh"
  exit 2
fi
if pgrep -f "hc_tj_marvin_bridge_node|run_x1l_all.sh|run_hc_tj_all.sh" >/dev/null 2>&1; then
  err "检测到旧 X1/X1L 硬件驱动仍在运行；请先停止旧进程，避免重复控制真机。"
  exit 2
fi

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
ENABLE_GPIO_ESTOP=false
EXTRA_UPPER_ARGS=()

_parse_bool() {
  case "${1,,}" in
    true|1|yes|on) echo "true" ;;
    false|0|no|off) echo "false" ;;
    *) return 1 ;;
  esac
}

for arg in "$@"; do
  case "${arg,,}" in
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
    --no-d405|d405:=*)
      # Accepted for X1 CLI parity.
      ;;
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
export HC_X1L_CAMERA_DOMAIN_ID="${HC_X1L_CAMERA_DOMAIN_ID:-21}"
export HC_X1L_CYCLONEDDS_URI="${HC_X1L_CYCLONEDDS_URI:-file://${PROJECT_ROOT}/src/hc_tj/hc_tj_camera_bridge/config/cyclonedds_domain21.xml}"

# 主控域默认固定为 Domain 0 + FastDDS，防止 ~/.bashrc 注入的相机域 CycloneDDS 环境污染主控节点。
# 如需显式覆盖主控域或 RMW，请使用 HC_X1_ROS_DOMAIN_ID / HC_X1_RMW_IMPLEMENTATION。
if [[ -n "${HC_X1_ROS_DOMAIN_ID:-}" ]]; then
  export ROS_DOMAIN_ID="${HC_X1_ROS_DOMAIN_ID}"
else
  if [[ -n "${ROS_DOMAIN_ID:-}" && "${ROS_DOMAIN_ID}" != "0" ]]; then
    log "忽略当前 Shell 继承的 ROS_DOMAIN_ID=${ROS_DOMAIN_ID}，主控域固定为 0（如需覆盖请设置 HC_X1_ROS_DOMAIN_ID）"
  fi
  export ROS_DOMAIN_ID=0
fi
export ROS_LOCALHOST_ONLY="${ROS_LOCALHOST_ONLY:-0}"

if [[ -n "${HC_X1_RMW_IMPLEMENTATION:-}" ]]; then
  export RMW_IMPLEMENTATION="${HC_X1_RMW_IMPLEMENTATION}"
else
  if [[ -n "${RMW_IMPLEMENTATION:-}" && "${RMW_IMPLEMENTATION}" != "rmw_fastrtps_cpp" ]]; then
    log "忽略当前 Shell 继承的 RMW_IMPLEMENTATION=${RMW_IMPLEMENTATION}，主控域固定为 rmw_fastrtps_cpp（如需覆盖请设置 HC_X1_RMW_IMPLEMENTATION）"
  fi
  export RMW_IMPLEMENTATION="rmw_fastrtps_cpp"
fi

if [[ "${RMW_IMPLEMENTATION}" != "rmw_cyclonedds_cpp" ]]; then
  unset CYCLONEDDS_URI
fi

if [[ "${ENABLE_CAMERA}" == true && "${ROS_DOMAIN_ID}" == "${HC_X1L_CAMERA_DOMAIN_ID}" ]]; then
  err "主控域 ROS_DOMAIN_ID (${ROS_DOMAIN_ID}) 不能与相机域 HC_X1L_CAMERA_DOMAIN_ID (${HC_X1L_CAMERA_DOMAIN_ID}) 相同；请更换 HC_X1_ROS_DOMAIN_ID 或关闭相机 (--no-camera)。"
  exit 2
fi

DEFAULT_SHM_PROFILE="${HOME}/shm_profile.xml"
if [[ -z "${FASTRTPS_DEFAULT_PROFILES_FILE:-}" && -n "${FASTDDS_DEFAULT_PROFILES_FILE:-}" ]]; then
  export FASTRTPS_DEFAULT_PROFILES_FILE="${FASTDDS_DEFAULT_PROFILES_FILE}"
elif [[ -z "${FASTDDS_DEFAULT_PROFILES_FILE:-}" && -n "${FASTRTPS_DEFAULT_PROFILES_FILE:-}" ]]; then
  export FASTDDS_DEFAULT_PROFILES_FILE="${FASTRTPS_DEFAULT_PROFILES_FILE}"
fi
if [[ -z "${FASTRTPS_DEFAULT_PROFILES_FILE:-}" && -f "${DEFAULT_SHM_PROFILE}" ]]; then
  export FASTRTPS_DEFAULT_PROFILES_FILE="${DEFAULT_SHM_PROFILE}"
fi
if [[ -z "${FASTDDS_DEFAULT_PROFILES_FILE:-}" && -f "${DEFAULT_SHM_PROFILE}" ]]; then
  export FASTDDS_DEFAULT_PROFILES_FILE="${DEFAULT_SHM_PROFILE}"
fi

export PYTHONUNBUFFERED=1
export RMW_FASTRTPS_PUBLICATION_MODE="${RMW_FASTRTPS_PUBLICATION_MODE:-ASYNCHRONOUS}"

# 清理前序进程异常退出遗留且当前无任何进程持有锁的 FastDDS SHM 端口段，避免 pthread_cond 损坏导致 330ms 轮询退化
/usr/bin/python3 - <<'PY' 2>/dev/null || true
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
export MARVIN_CONTRL_SDK_SUBDIR="${MARVIN_CONTRL_SDK_SUBDIR:-contrlSDK100343}"
export OMNIHAND_SDK_ROOT="${OMNIHAND_SDK_ROOT:-${PROJECT_ROOT}/vendor/omnihand}"

set +u
source /opt/ros/humble/setup.bash
source "${PROJECT_ROOT}/install/setup.bash"
set -u

if [[ "${ENABLE_HANDS}" == true ]]; then
  log "在前台完成 OmniHand UART 权限与 pinmux 检查..."
  bash "${PROJECT_ROOT}/src/omnihand_o10_rs485_bridge/run_omnihand_rs485.sh" \
    --prepare-only
  export RS485_HAND_SKIP_UART_CONFIG=true
fi

HARDWARE_CFG="${PROJECT_ROOT}/install/hc_tj_marvin_bridge_cpp/share/hc_tj_marvin_bridge_cpp/config/hardware_x1l.yaml"
COMMON_CAMERA_CFG="${PROJECT_ROOT}/install/hc_tj_camera_bridge/share/hc_tj_camera_bridge/config/common_cameras.yaml"
CAMERA_CFG="${PROJECT_ROOT}/install/hc_tj_camera_bridge/share/hc_tj_camera_bridge/config/cameras_x1l.yaml"

NORMALIZED_ARGS=(
  "arms:=${ENABLE_ARMS}"
  "arms_control:=${ARMS_CONTROL}"
  "left_arm_control:=${LEFT_ARM_CONTROL}"
  "right_arm_control:=${RIGHT_ARM_CONTROL}"
  "waist:=${ENABLE_WAIST}"
  "waist_control:=${WAIST_CONTROL}"
  "${EXTRA_UPPER_ARGS[@]}"
)

log "ROS_DOMAIN_ID=${ROS_DOMAIN_ID}, RMW=${RMW_IMPLEMENTATION}, MARVIN_SDK=${MARVIN_CONTRL_SDK_SUBDIR}"
log "日志目录: ${LOG_DIR}"

# 12 核分区 CPU 隔离策略：统一从共享 cpu_topology.env / common_env.sh 加载（消除多处重复配置）
SUPPORT_TASKSET=()
MEDIA_TASKSET=()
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
  # 独立部署兜底：直接读取主机级 /etc/hc-robot/cpu_topology.env 或 ~/.config/hc-robot/cpu_topology.env
  for _topo_f in "${HC_CPU_TOPOLOGY_FILE:-}" "/etc/hc-robot/cpu_topology.env" "${HOME}/.config/hc-robot/cpu_topology.env"; do
    if [[ -n "${_topo_f}" && -f "${_topo_f}" ]]; then
      # shellcheck disable=SC1090
      source "${_topo_f}"
      export HC_CPU_TOPOLOGY_RESOLVED="${_topo_f}"
      break
    fi
  done
  if pgrep -f "[j]oint_driver_redis" >/dev/null 2>&1; then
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
  [[ "${HC_X1_SUPPORT_CPUS}" != "off" ]] && {
    SUPPORT_TASKSET=(taskset -c "${HC_X1_SUPPORT_CPUS}")
    taskset -pc "${HC_X1_SUPPORT_CPUS}" "$$" >/dev/null 2>&1 || true
  }
  [[ "${HC_X1_MEDIA_CPUS}" != "off" ]] && MEDIA_TASKSET=(taskset -c "${HC_X1_MEDIA_CPUS}")
  log "启用 12 核分区绑核 (${HC_CPU_TOPOLOGY_RESOLVED:-builtin}): Marvin 100Hz 主线程->CPU ${HC_MARVIN_RT_CPU}, 驱动支撑->CPU ${HC_X1_SUPPORT_CPUS}, 相机压缩/转发->CPU ${HC_X1_MEDIA_CPUS}"
fi

: >"${LOG_DIR}/drivers/upper_body.log"
log "启动 X1L 上半身驱动 (Marvin 双臂 + JointDriver 4-DOF 腰部 + 内置 C++ 100Hz 关节平滑)..."
MARVIN_NICE_PREFIX=()
if nice -n "${HC_MARVIN_NICE:--15}" true >/dev/null 2>&1; then
  MARVIN_NICE_PREFIX=(nice -n "${HC_MARVIN_NICE:--15}")
fi
setsid "${SUPPORT_TASKSET[@]}" "${MARVIN_NICE_PREFIX[@]}" bash "${PROJECT_ROOT}/src/hc_tj/run_hc_tj.sh" \
  "hardware_config:=${HARDWARE_CFG}" \
  "${NORMALIZED_ARGS[@]}" \
  >"${LOG_DIR}/drivers/upper_body.log" 2>&1 &
PIDS+=("$!")

if [[ "${ENABLE_CHASSIS}" == true ]]; then
  log "启动 X1L 底盘桥接 (control:=${CHASSIS_CONTROL})..."
  setsid "${SUPPORT_TASKSET[@]}" bash "${PROJECT_ROOT}/src/hc_tj/run_chassis_bridge.sh" \
    "control:=${CHASSIS_CONTROL}" \
    >"${LOG_DIR}/drivers/chassis.log" 2>&1 &
  PIDS+=("$!")
fi

if [[ "${ENABLE_HANDS}" == true ]]; then
  log "启动 X1L 双手 OmniHand RS485 桥接 (control:=${HANDS_CONTROL}, Domain ${ROS_DOMAIN_ID}, DDS=${FASTRTPS_DEFAULT_PROFILES_FILE:-default})..."
  setsid "${SUPPORT_TASKSET[@]}" bash "${PROJECT_ROOT}/src/omnihand_o10_rs485_bridge/run_omnihand_rs485.sh" \
    --skip-uart-config \
    "enable_control:=${HANDS_CONTROL}" \
    >"${LOG_DIR}/drivers/hands.log" 2>&1 &
  PIDS+=("$!")
fi

CPP_SMOOTHER_ENABLED="$(PYTHONPATH="${PROJECT_ROOT}" /usr/bin/python3 - "${HARDWARE_CFG}" <<'PY'
import sys
from hc_x1.yaml_loader import load_yaml_with_base
try:
    cfg = load_yaml_with_base(sys.argv[1])
    sm = cfg.get("command_smoothing")
    enabled = True if sm is None else bool(sm.get("enabled", True))
except Exception:
    enabled = True
print("true" if enabled else "false")
PY
)"

if [[ "${CPP_SMOOTHER_ENABLED}" == "true" && "${HC_X1_FORCE_PYTHON_SMOOTHER:-0}" != "1" ]]; then
  log "已由 hc_tj_marvin_bridge_cpp 内置 C++ 100 Hz 实时环直接接管 /action/joint_states 平滑（跳过独立 Python smoother 进程）"
else
  log "启动 X1L 100 Hz Python 关节命令平滑节点..."
  SMOOTHER_CPU="${HC_X1_SMOOTHER_CPU:-}"
  SMOOTHER_COMMAND=(/usr/bin/python3 -u
    "${PROJECT_ROOT}/hc_x1/joint_command_smoother.py"
    --config "${PROJECT_ROOT}/config/x1l_hardware.yaml")
  for arg in "${NORMALIZED_ARGS[@]}"; do
    SMOOTHER_COMMAND+=("--launch-arg=${arg}")
  done
  if [[ -n "${SMOOTHER_CPU}" && "${SMOOTHER_CPU}" != "off" ]]; then
    SMOOTHER_COMMAND=(taskset -c "${SMOOTHER_CPU}" "${SMOOTHER_COMMAND[@]}")
  elif ((${#SUPPORT_TASKSET[@]})); then
    SMOOTHER_COMMAND=("${SUPPORT_TASKSET[@]}" "${SMOOTHER_COMMAND[@]}")
  fi
  setsid "${SMOOTHER_COMMAND[@]}" >"${LOG_DIR}/joint_smoother.log" 2>&1 &
  PIDS+=("$!")
fi

if [[ "${ENABLE_CAMERA}" == true ]]; then
  if command -v systemctl >/dev/null 2>&1 && ! systemctl is-active --quiet watchdog-camera-driver.service; then
    log "警告: watchdog-camera-driver.service 未运行，Domain ${HC_X1L_CAMERA_DOMAIN_ID} 相机图像可能缺失"
  fi
  if pgrep -f "image_jpeg_compressor|depth_png_compressor|camera_domain_relay.py|camera_calibration_json_bridge" >/dev/null 2>&1; then
    log "清理旧相机桥接进程..."
    pkill -f "image_jpeg_compressor" 2>/dev/null || true
    pkill -f "depth_png_compressor" 2>/dev/null || true
    pkill -f "camera_domain_relay.py" 2>/dev/null || true
    pkill -f "camera_calibration_json_bridge" 2>/dev/null || true
    sleep 1
  fi

  rm -f /dev/shm/hc_cam_clock_*.offset || true
  CAM_SPECS=()
  if [[ "${ENABLE_HEAD_CAMERA}" == true ]]; then
    CAM_SPECS+=("image_jpeg_compressor:camera_bridge_head" "depth_png_compressor:camera_bridge_head_depth")
  fi
  if [[ "${ENABLE_WRIST_CAMERAS}" == true ]]; then
    CAM_SPECS+=(
      "image_jpeg_compressor:camera_bridge_left_wrist"
      "depth_png_compressor:camera_bridge_left_wrist_depth"
      "image_jpeg_compressor:camera_bridge_right_wrist"
      "depth_png_compressor:camera_bridge_right_wrist_depth"
    )
  fi

  CAM_NICE_PREFIX=()
  if nice -n "${HC_X1_CAMERA_NICE:--3}" true >/dev/null 2>&1; then
    CAM_NICE_PREFIX=(nice -n "${HC_X1_CAMERA_NICE:--3}")
  fi

  for spec in "${CAM_SPECS[@]}"; do
    bin_name="${spec%%:*}"
    node="${spec##*:}"
    log "启动 X1L 相机压缩节点 ${node} (${bin_name}, Domain ${HC_X1L_CAMERA_DOMAIN_ID})..."
    setsid "${MEDIA_TASKSET[@]}" "${CAM_NICE_PREFIX[@]}" bash -c '
      set +u
      source /opt/ros/humble/setup.bash
      source "$1/install/setup.bash"
      set -u
      export ROS_DOMAIN_ID="$2"
      export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
      if [[ -f "${3#file://}" ]]; then
        export CYCLONEDDS_URI="$3"
      fi
      unset FASTRTPS_DEFAULT_PROFILES_FILE FASTDDS_DEFAULT_PROFILES_FILE
      if [[ -f "$7" ]]; then
        exec "$1/install/hc_tj_camera_bridge/lib/hc_tj_camera_bridge/$6" \
          --ros-args -r "__node:=$4" --params-file "$7" --params-file "$5"
      else
        exec "$1/install/hc_tj_camera_bridge/lib/hc_tj_camera_bridge/$6" \
          --ros-args -r "__node:=$4" --params-file "$5"
      fi
    ' _ "${PROJECT_ROOT}" "${HC_X1L_CAMERA_DOMAIN_ID}" "${HC_X1L_CYCLONEDDS_URI}" "${node}" "${CAMERA_CFG}" "${bin_name}" "${COMMON_CAMERA_CFG}" \
      >"${LOG_DIR}/${node}.log" 2>&1 &
    PIDS+=("$!")
  done

  log "启动 X1L 跨域相机转发 (Domain ${HC_X1L_CAMERA_DOMAIN_ID} -> Domain ${ROS_DOMAIN_ID})..."
  setsid "${MEDIA_TASKSET[@]}" "${CAM_NICE_PREFIX[@]}" bash -c '
    (
      set +u
      source /opt/ros/humble/setup.bash
      CAMERA_WS_SETUP="${HC_X1L_CAMERA_WS:-${HOME}/Projects/ROS2_WS}/install/setup.bash"
      [[ -f "${CAMERA_WS_SETUP}" ]] && source "${CAMERA_WS_SETUP}"
      source "$1/install/setup.bash"
      set -u
      export ROS_DOMAIN_ID="$2"
      export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
      if [[ -f "${3#file://}" ]]; then
        export CYCLONEDDS_URI="$3"
      fi
      unset FASTRTPS_DEFAULT_PROFILES_FILE FASTDDS_DEFAULT_PROFILES_FILE
      exec python3 "$1/hc_x1/camera_domain_relay.py" --mode read
    ) | (
      set +u
      source /opt/ros/humble/setup.bash
      CAMERA_WS_SETUP="${HC_X1L_CAMERA_WS:-${HOME}/Projects/ROS2_WS}/install/setup.bash"
      [[ -f "${CAMERA_WS_SETUP}" ]] && source "${CAMERA_WS_SETUP}"
      source "$1/install/setup.bash"
      set -u
      export ROS_DOMAIN_ID="$4"
      export RMW_IMPLEMENTATION="$5"
      if [[ "$5" != "rmw_cyclonedds_cpp" ]]; then
        unset CYCLONEDDS_URI
      fi
      if [[ -n "$6" && -f "$6" ]]; then
        export FASTRTPS_DEFAULT_PROFILES_FILE="$6"
        export FASTDDS_DEFAULT_PROFILES_FILE="$6"
      fi
      exec python3 "$1/hc_x1/camera_domain_relay.py" --mode write
    )
  ' _ "${PROJECT_ROOT}" "${HC_X1L_CAMERA_DOMAIN_ID}" "${HC_X1L_CYCLONEDDS_URI}" \
      "${ROS_DOMAIN_ID}" "${RMW_IMPLEMENTATION}" "${FASTRTPS_DEFAULT_PROFILES_FILE:-}" \
    >"${LOG_DIR}/camera_domain_relay.log" 2>&1 &
  PIDS+=("$!")

  log "启动 X1L 相机内外参桥接 (Domain ${ROS_DOMAIN_ID})..."
  CALIB_PARAM_ARGS=(--params-file "${CAMERA_CFG}")
  if [[ -f "${COMMON_CAMERA_CFG}" ]]; then
    CALIB_PARAM_ARGS=(--params-file "${COMMON_CAMERA_CFG}" --params-file "${CAMERA_CFG}")
  fi
  setsid env RMW_FASTRTPS_PUBLICATION_MODE=SYNCHRONOUS "${SUPPORT_TASKSET[@]}" "${CAM_NICE_PREFIX[@]}" "${PROJECT_ROOT}/install/hc_tj_camera_bridge/lib/hc_tj_camera_bridge/camera_calibration_json_bridge" \
    --ros-args -r __node:=camera_bridge_head_calibration "${CALIB_PARAM_ARGS[@]}" \
    >"${LOG_DIR}/camera_calibration.log" 2>&1 &
  PIDS+=("$!")
fi

GPIO_ESTOP_PATH="${HC_GPIO_ESTOP_PATH:-/sys/class/gpio/gpio309/value}"
if [[ "${ENABLE_GPIO_ESTOP}" == true && -r "${GPIO_ESTOP_PATH}" ]]; then
  log "启动 X1L 物理急停桥接 (${GPIO_ESTOP_PATH})..."
  setsid "${SUPPORT_TASKSET[@]}" bash -c 'set +u; source /opt/ros/humble/setup.bash; set -u; exec /usr/bin/python3 -u "$1" --gpio-path "$2" --trigger-value "$3"' \
    _ "${PROJECT_ROOT}/hc_x1/gpio_estop_bridge.py" "${GPIO_ESTOP_PATH}" "${HC_GPIO_ESTOP_TRIGGER:-1}" \
    >"${LOG_DIR}/gpio_estop.log" 2>&1 &
  PIDS+=("$!")
fi

CHECK_ARGS=(--hardware-config "${HARDWARE_CFG}"
  --log "${LOG_DIR}/drivers/upper_body.log"
  --timeout "${HC_X1_STARTUP_TIMEOUT_SEC:-60}")
for pid in "${PIDS[@]}"; do CHECK_ARGS+=(--pid "${pid}"); done
for arg in "${NORMALIZED_ARGS[@]}"; do CHECK_ARGS+=(--launch-arg="${arg}"); done
log "等待 X1L 硬件初始化与标准关节接口就绪（最多 ${HC_X1_STARTUP_TIMEOUT_SEC:-60} 秒）..."
if /usr/bin/python3 -u "${PROJECT_ROOT}/hc_x1/startup_check.py" "${CHECK_ARGS[@]}"; then
  :
else
  status=$?
  err "HC_X1L 启动失败；请先排除上方故障。正在清理本次启动的进程。"
  exit "${status}"
fi

log "HC_X1L 已启动；标准接口为 /action/*、/observation/*、/control/*、/status/*。按 Ctrl+C 只停止 X1L 硬件侧。"
set +e
wait -n "${PIDS[@]}"
status=$?
set -e
if [[ ${status} -ne 0 ]]; then err "子进程异常退出，请检查 ${LOG_DIR}"; fi
exit "${status}"
