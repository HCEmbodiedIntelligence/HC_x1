#!/usr/bin/env bash
set -euo pipefail

PROJECT_ROOT="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
SUBCMD="${1:-help}"
(($#)) && shift || true

usage() {
  cat <<'EOF'
用法: ./hc_x1_ctl.sh <start|stop|status|logs|restart-cameras|check> [选项]

子命令:
  start [--daemon|--foreground|-f] [参数...]
      启动 X1L 硬件进程组并等待初始化与回零检查通过（默认后台守护模式 --daemon）。
      支持与 ./start.sh 完全一致的设备与控制开关（如 arms_control:=false、--no-camera）。
  stop [--timeout SEC] [--json]
      安全停止当前运行中的 X1L 硬件进程组并释放硬件锁（幂等）。
  status [--json]
      查看会话状态、motion / cameras 故障域健康度以及各组件 PID/PGID 与重启统计。
  logs [组件|motion|cameras|supervisor|all] [-f|--follow] [-n LINES] [--list] [--session ID]
      查看或实时跟踪组件日志，无需手动查找 runtime/session_* 目录。
  restart-cameras [--timeout SEC] [--json]
      仅重启相机压缩、跨域转发与内外参桥接节点，不中断机械臂 100 Hz 控制，不触发回零。
  check
      执行只读 ROS 2 标准话题发布/订阅契约检查（调用 ./check.sh）。
EOF
}

case "${SUBCMD}" in
  start)
    MODE="daemon"
    FORWARD_ARGS=()
    for arg in "$@"; do
      case "${arg}" in
        -h|--help)
          usage
          exit 0
          ;;
        --daemon)
          MODE="daemon"
          ;;
        --foreground|-f)
          MODE="foreground"
          ;;
        *)
          FORWARD_ARGS+=("${arg}")
          ;;
      esac
    done
    export HC_X1_SUPERVISOR_MODE="${MODE}"
    exec "${PROJECT_ROOT}/start.sh" "${FORWARD_ARGS[@]}"
    ;;
  stop|status|logs|restart-cameras)
    PYTHONPATH="${PROJECT_ROOT}${PYTHONPATH:+:${PYTHONPATH}}" \
      exec /usr/bin/python3 -u -m hc_x1.supervisor "${SUBCMD}" --project-root "${PROJECT_ROOT}" "$@"
    ;;
  check)
    exec "${PROJECT_ROOT}/check.sh" "$@"
    ;;
  -h|--help|help)
    usage
    exit 0
    ;;
  *)
    echo "[HC_X1L ERR] 未知子命令: ${SUBCMD}（运行 ./hc_x1_ctl.sh --help 查看帮助）" >&2
    exit 2
    ;;
esac
