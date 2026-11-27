#!/usr/bin/env python3
"""Low-latency X1 control and state bridge for the HC standard interface."""

from __future__ import annotations

import os

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node

try:
    from rclpy._rclpy_pybind11 import RCLError
except ImportError:
    RCLError = Exception



class HcX1ControlAdapter(Node):
    """Keep the process boundary without creating retired topic endpoints."""

    def __init__(self) -> None:
        super().__init__("hc_x1_control_adapter")
        self.get_logger().info(
            "Legacy control bridges disabled; hardware drivers use standard topics directly"
        )


def main() -> None:
    domain_id = int(os.environ.get("ROS_DOMAIN_ID", 14))
    rclpy.init(domain_id=domain_id)
    node = None
    try:
        node = HcX1ControlAdapter()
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
    main()
