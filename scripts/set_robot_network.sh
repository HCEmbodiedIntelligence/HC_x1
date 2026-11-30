#!/usr/bin/env bash
# Configure the single robot wired DDS IP parameter and regenerate ~/shm_profile.xml.
set -Eeuo pipefail

usage() {
  cat <<'EOF'
用法: set_robot_network.sh <WIRED_IP | auto> [选项]

单参数更新机器人对外有线（推理/路由器）IP 配置：
  1. 写入 ~/.config/hc_robot/network.env
  2. 重新生成 ~/shm_profile.xml（HC_X1、camera_bridge、HC-teleop-robotic 与交互 shell 统一复用，无需重编）
  3. 核查有线网卡 IP 与 chrony 状态

选项:
  --iface <IFACE>         指定对外有线网卡名（默认 eno1）
  --internal-ip <IP>      指定机内有线接口 IP（默认 192.168.0.5）
  -h, --help              显示帮助

示例:
  ./scripts/set_robot_network.sh 192.168.8.7
  ./scripts/set_robot_network.sh auto
EOF
}

if [[ $# -lt 1 ]]; then
  usage >&2
  exit 2
fi

TARGET_IP=""
WIRED_IFACE="${HC_ROBOT_WIRED_IFACE:-eno1}"
INTERNAL_IP="${HC_ROBOT_INTERNAL_IP:-192.168.0.5}"

while [[ $# -gt 0 ]]; do
  case "$1" in
    -h|--help)
      usage
      exit 0
      ;;
    --iface)
      [[ $# -ge 2 ]] || { echo "--iface 需要网卡名" >&2; exit 2; }
      WIRED_IFACE="$2"
      shift 2
      ;;
    --internal-ip)
      [[ $# -ge 2 ]] || { echo "--internal-ip 需要 IPv4 地址" >&2; exit 2; }
      INTERNAL_IP="$2"
      shift 2
      ;;
    -*)
      echo "未知选项: $1" >&2
      usage >&2
      exit 2
      ;;
    *)
      if [[ -z "${TARGET_IP}" ]]; then
        TARGET_IP="$1"
        shift
      else
        echo "多余的位置参数: $1" >&2
        usage >&2
        exit 2
      fi
      ;;
  esac
done

[[ -n "${TARGET_IP}" ]] || { usage >&2; exit 2; }

SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
HELPER="${SCRIPT_DIR}/robot_dds_profile.py"
ENV_FILE="${HC_ROBOT_NETWORK_ENV:-${HOME}/.config/hc_robot/network.env}"
PROFILE_OUT="${HC_ROBOT_DDS_PROFILE:-${HOME}/shm_profile.xml}"
PYTHON="$(command -v python3)"

"${PYTHON}" "${HELPER}" write-env \
  --ip "${TARGET_IP}" \
  --iface "${WIRED_IFACE}" \
  --internal-ip "${INTERNAL_IP}" \
  --env-file "${ENV_FILE}"
echo "[set-robot-network] 已写入配置: ${ENV_FILE} (wired=${TARGET_IP}, iface=${WIRED_IFACE}, internal=${INTERNAL_IP})"

RESOLVED="$("${PYTHON}" "${HELPER}" ensure \
  --output "${PROFILE_OUT}" \
  --env-file "${ENV_FILE}" \
  --shell)"
eval "${RESOLVED}"
echo "[set-robot-network] 已更新 FastDDS: ${HC_ROBOT_DDS_PROFILE} (internal=${HC_ROBOT_INTERNAL_IP}, wired=${HC_ROBOT_WIRED_IP})"

CURRENT_IFACE_IPS="$(ip -4 -o addr show dev "${HC_ROBOT_WIRED_IFACE}" scope global 2>/dev/null | awk '{print $4}' | cut -d/ -f1 || true)"
if [[ -n "${CURRENT_IFACE_IPS}" ]] && ! grep -Fxq "${HC_ROBOT_WIRED_IP}" <<<"${CURRENT_IFACE_IPS}"; then
  echo "[set-robot-network] 提示: 网卡 ${HC_ROBOT_WIRED_IFACE} 当前 IPv4 为 [${CURRENT_IFACE_IPS//$'\n'/, }]，与配置的 ${HC_ROBOT_WIRED_IP} 不同。" >&2
fi

if command -v systemctl >/dev/null 2>&1; then
  CHRONY_STATE="$(systemctl is-active chrony 2>/dev/null || true)"
  echo "[set-robot-network] chrony.service 状态: ${CHRONY_STATE:-unknown}"
fi

echo "[set-robot-network] 完成。重启 HC_X1 与 HC-teleop-robotic 后全部节点自动生效。"

