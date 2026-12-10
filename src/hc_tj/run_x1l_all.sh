#!/usr/bin/env bash
# X1L 真机一键启动：Marvin 双臂 + JointDriver 4 自由度腰部(默认只读) + 头部/左右腕相机桥接
#
# 用法:
#   ./run_x1l_all.sh                         # 默认腰部只读 (waist_control:=false)
#   ./run_x1l_all.sh waist_control:=true     # 开启腰部 SPEED_J (action 26) 控制
#   ./run_x1l_all.sh arms:=false             # 仅腰部 + 相机调试
#   ./run_x1l_all.sh --no-camera             # 不启动相机桥接
#   ./run_x1l_all.sh chassis:=true           # 同时启动底盘桥接
#
# 注意：启动真机双臂前，需先在机器上停掉占用 Marvin 的旧看门狗：
#   sudo systemctl stop watchdog-arm-control.service

set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
TELEOP_WS="$(cd "${SCRIPT_DIR}/../.." && pwd)"

ENABLE_CAMERA=true
ENABLE_WRIST_CAMERAS=true
ENABLE_CHASSIS=false
ENABLE_GPIO_ESTOP=true
WAIST_CONTROL="false"
UPPER_BODY_ARGS=()
CHASSIS_ARGS=()

for arg in "$@"; do
  case "${arg,,}" in
    --no-camera|camera:=false|camera:=0|camera:=no|camera:=off)
      ENABLE_CAMERA=false
      ;;
    camera:=true|camera:=1|camera:=yes|camera:=on)
      ENABLE_CAMERA=true
      ;;
    wrist_cameras:=false|wrist_cameras:=0|wrist_cameras:=no|wrist_cameras:=off)
      ENABLE_WRIST_CAMERAS=false
      ;;
    chassis:=true|chassis:=1|chassis:=yes|chassis:=on)
      ENABLE_CHASSIS=true
      ;;
    chassis:=false|--no-chassis)
      ENABLE_CHASSIS=false
      ;;
    chassis_control:=false)
      CHASSIS_ARGS+=(control:=false)
      ;;
    chassis_control:=true)
      CHASSIS_ARGS+=(control:=true)
      ;;
    waist_control:=true|waist_control:=1|waist_control:=yes|waist_control:=on)
      WAIST_CONTROL="true"
      ;;
    waist_control:=false|waist_control:=0|waist_control:=no|waist_control:=off)
      WAIST_CONTROL="false"
      ;;
    --no-gpio-estop|gpio_estop:=false|gpio_estop:=0|gpio_estop:=no|gpio_estop:=off)
      ENABLE_GPIO_ESTOP=false
      ;;
    gpio_estop:=true|gpio_estop:=1|gpio_estop:=yes|gpio_estop:=on)
      ENABLE_GPIO_ESTOP=true
      ;;
    *)
      UPPER_BODY_ARGS+=("$arg")
      ;;
  esac
done

export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-0}"

HARDWARE_CFG="${TELEOP_WS}/install/hc_tj_marvin_bridge_cpp/share/hc_tj_marvin_bridge_cpp/config/hardware_x1l.yaml"
CAMERA_CFG="${TELEOP_WS}/install/hc_tj_camera_bridge/share/hc_tj_camera_bridge/config/cameras_x1l.yaml"

LOG_DIR="${HC_TJ_LOG_DIR:-/tmp/hc_x1l_logs_$$}"
mkdir -p "${LOG_DIR}"
PIDS=()
STARTED=()

log() {
  echo "[hc_x1l_all] $*"
}

cleanup() {
  local pid
  for pid in "${PIDS[@]}"; do
    kill -TERM "-${pid}" 2>/dev/null || kill -TERM "${pid}" 2>/dev/null || true
  done
  sleep 1
  for pid in "${PIDS[@]}"; do
    kill -KILL "-${pid}" 2>/dev/null || kill -KILL "${pid}" 2>/dev/null || true
  done
}
trap 'cleanup; exit 0' INT TERM
trap cleanup EXIT

start_component() {
  local name="$1"
  local script="$2"
  shift 2
  setsid bash "${script}" "$@" >"${LOG_DIR}/${name}.log" 2>&1 &
  local pid=$!
  PIDS+=("${pid}")
  STARTED+=("${name}")
  log "${name} PID=${pid} 日志: ${LOG_DIR}/${name}.log"
}

if ! redis-cli -h 127.0.0.1 -p 6379 ping >/dev/null 2>&1; then
  log "错误: Redis (127.0.0.1:6379) 不可达"
  exit 1
fi

if [[ "${ENABLE_CAMERA}" == true ]] && pgrep -f "ros2 launch hc_tj_camera_bridge camera_bridge.launch.py" >/dev/null 2>&1; then
  log "清理旧 camera_bridge 进程..."
  pkill -f "camera_bridge.launch.py" 2>/dev/null || true
  pkill -f "image_jpeg_compressor" 2>/dev/null || true
  pkill -f "depth_png_compressor" 2>/dev/null || true
  pkill -f "camera_calibration_json_bridge" 2>/dev/null || true
  sleep 1
fi

log "ROS_DOMAIN_ID=${ROS_DOMAIN_ID}, waist_control=${WAIST_CONTROL}, wrist_cameras=${ENABLE_WRIST_CAMERAS}"
start_component upper_body "${SCRIPT_DIR}/run_hc_tj.sh" \
  "hardware_config:=${HARDWARE_CFG}" \
  "waist_control:=${WAIST_CONTROL}" \
  "${UPPER_BODY_ARGS[@]}"

if [[ "${ENABLE_CHASSIS}" == true ]]; then
  start_component chassis "${SCRIPT_DIR}/run_chassis_bridge.sh" "${CHASSIS_ARGS[@]}"
fi

if [[ "${ENABLE_CAMERA}" == true ]]; then
  start_component camera "${SCRIPT_DIR}/run_camera_bridge.sh" \
    "config_file:=${CAMERA_CFG}" \
    "enable_wrist_bridges:=${ENABLE_WRIST_CAMERAS}"
fi

GPIO_ESTOP_PATH="${HC_GPIO_ESTOP_PATH:-/sys/class/gpio/gpio309/value}"
if [[ "${ENABLE_GPIO_ESTOP}" == true && -r "${GPIO_ESTOP_PATH}" ]]; then
  setsid bash -c 'set +u; source /opt/ros/humble/setup.bash; set -u; exec /usr/bin/python3 -u "$1" --gpio-path "$2" --trigger-value "$3"' \
    _ "${TELEOP_WS}/hc_x1/gpio_estop_bridge.py" "${GPIO_ESTOP_PATH}" "${HC_GPIO_ESTOP_TRIGGER:-1}" \
    >"${LOG_DIR}/gpio_estop.log" 2>&1 &
  pid=$!
  PIDS+=("${pid}")
  STARTED+=("gpio_estop")
  log "gpio_estop PID=${pid} 日志: ${LOG_DIR}/gpio_estop.log"
fi

log "已全部启动: ${STARTED[*]}（日志目录: ${LOG_DIR}）"
while true; do
  for i in "${!PIDS[@]}"; do
    if ! kill -0 "${PIDS[$i]}" 2>/dev/null; then
      log "子进程 ${STARTED[$i]} (PID ${PIDS[$i]}) 已退出，请查看: ${LOG_DIR}/${STARTED[$i]}.log"
      wait "${PIDS[$i]}" || true
      exit 1
    fi
  done
  sleep 2
done
