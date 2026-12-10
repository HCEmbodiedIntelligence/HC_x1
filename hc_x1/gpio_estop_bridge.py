#!/usr/bin/env python3
"""Physical GPIO emergency stop bridge for HC_X1 and HC-teleop-robotic."""

from __future__ import annotations

import argparse
import json
import os
import sys
import threading
import time
import urllib.error
import urllib.request
from pathlib import Path

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Bool, Float64MultiArray

try:
    from rclpy._rclpy_pybind11 import RCLError
except ImportError:
    RCLError = Exception


class GpioEstopBridge(Node):
    """Monitor a sysfs GPIO input and broadcast emergency stop on trigger."""

    def __init__(self, args: argparse.Namespace) -> None:
        super().__init__("hc_x1_gpio_estop_bridge")
        self.gpio_path = Path(args.gpio_path)
        self.trigger_value = int(args.trigger_value)
        self.poll_hz = max(1.0, float(args.poll_hz))
        self.debounce_count = max(1, int(args.debounce_count))
        self.republish_period = 1.0 / max(0.5, float(args.republish_hz))
        self.stop_topic = str(args.stop_topic)
        self.base_command_topic = str(args.base_command_topic)
        self.middleware_stop_url = str(args.middleware_stop_url)

        reliable_qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            history=HistoryPolicy.KEEP_LAST,
            depth=10,
        )
        self.stop_pub = self.create_publisher(Bool, self.stop_topic, reliable_qos)
        self.base_pub = self.create_publisher(
            Float64MultiArray, self.base_command_topic, 10
        )

        self.estop_active = False
        self._pending_state: bool | None = None
        self._pending_count = 0
        self._last_republish_time = 0.0
        self._last_read_error_time = 0.0
        self._initialized = False

        self.timer = self.create_timer(1.0 / self.poll_hz, self._poll_callback)

    def _read_gpio(self) -> int | None:
        try:
            raw = self.gpio_path.read_text(encoding="utf-8").strip()
            return int(raw)
        except (OSError, ValueError) as exc:
            now = time.monotonic()
            if now - self._last_read_error_time >= 5.0:
                self.get_logger().warning(
                    f"读取物理急停 GPIO 失败 ({self.gpio_path}): {exc}"
                )
                self._last_read_error_time = now
            return None

    def _publish_stop_commands(self) -> None:
        self.stop_pub.publish(Bool(data=True))
        self.base_pub.publish(Float64MultiArray(data=[0.0, 0.0, 0.0]))

    def _notify_middleware_async(self, gpio_val: int) -> None:
        def _post() -> None:
            if not self.middleware_stop_url:
                return
            payload = json.dumps(
                {"reason": f"physical GPIO 309 emergency stop (value={gpio_val})"}
            ).encode("utf-8")
            req = urllib.request.Request(
                self.middleware_stop_url,
                data=payload,
                headers={"Content-Type": "application/json"},
                method="POST",
            )
            try:
                with urllib.request.urlopen(req, timeout=1.5) as resp:
                    resp.read()
            except (urllib.error.URLError, TimeoutError, OSError) as exc:
                self.get_logger().warning(f"通知中间件急停失败: {exc}")

        threading.Thread(target=_post, daemon=True).start()

    def _poll_callback(self) -> None:
        val = self._read_gpio()
        if val is None:
            return

        raw_triggered = val == self.trigger_value
        if not self._initialized:
            self._initialized = True
            self.get_logger().info(
                f"监听物理急停 GPIO: {self.gpio_path}, 当前值={val}, 触发值={self.trigger_value}"
            )
            if raw_triggered:
                self.estop_active = True
                self._last_republish_time = time.monotonic()
                self._publish_stop_commands()
                self._notify_middleware_async(val)
                self.get_logger().warning(
                    f"启动时物理急停已触发 (GPIO={val})：已发布 {self.stop_topic}=true、底盘零速并通知中间件"
                )
            return

        if raw_triggered != self.estop_active:
            if self._pending_state is raw_triggered:
                self._pending_count += 1
            else:
                self._pending_state = raw_triggered
                self._pending_count = 1

            if self._pending_count >= self.debounce_count:
                self.estop_active = raw_triggered
                self._pending_state = None
                self._pending_count = 0
                if self.estop_active:
                    self._last_republish_time = time.monotonic()
                    self._publish_stop_commands()
                    self._notify_middleware_async(val)
                    self.get_logger().warning(
                        f"物理急停触发 (GPIO={val})：已发布 {self.stop_topic}=true、底盘零速并通知中间件"
                    )
                else:
                    self.get_logger().info(
                        f"物理急停已复位 (GPIO={val})；软件安全锁保持激活，请确认安全后在网页端手动解除"
                    )
        else:
            self._pending_state = None
            self._pending_count = 0

        if self.estop_active:
            now = time.monotonic()
            if now - self._last_republish_time >= self.republish_period:
                self._last_republish_time = now
                self._publish_stop_commands()


def parse_args(argv: list[str] | None = None) -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="GPIO physical emergency stop bridge")
    parser.add_argument("--gpio-path", default="/sys/class/gpio/gpio309/value")
    parser.add_argument("--trigger-value", type=int, choices=(0, 1), default=1)
    parser.add_argument("--poll-hz", type=float, default=100.0)
    parser.add_argument("--debounce-count", type=int, default=2)
    parser.add_argument("--republish-hz", type=float, default=2.0)
    parser.add_argument("--stop-topic", default="/control/emergency_stop")
    parser.add_argument("--base-command-topic", default="/action/base/command")
    parser.add_argument(
        "--middleware-stop-url", default="http://127.0.0.1:7876/api/safety/stop"
    )
    return parser.parse_args(argv)


def main(argv: list[str] | None = None) -> None:
    args = parse_args(argv)
    domain_id = int(os.environ.get("ROS_DOMAIN_ID", "0"))
    rclpy.init(args=None, domain_id=domain_id)
    node = None
    try:
        node = GpioEstopBridge(args)
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException, RCLError):
        pass
    finally:
        if node is not None:
            try:
                node.destroy_node()
            except Exception:
                pass
        if rclpy.ok():
            try:
                rclpy.shutdown()
            except Exception:
                pass


if __name__ == "__main__":
    main(sys.argv[1:])
