#!/usr/bin/env python3
"""Optional custom camera adapter for HC topics.

Head and D405 camera streams are now published directly to
/observation/cameras/* by C++ compressor nodes, avoiding intermediate
/io_teleop topics and Python relay overhead.
"""

from __future__ import annotations

import os

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import CompressedImage

try:
    from rclpy._rclpy_pybind11 import RCLError
except ImportError:
    RCLError = Exception


def camera_qos() -> QoSProfile:
    """Large images are live data: retain one frame and never build a queue."""
    return QoSProfile(
        reliability=ReliabilityPolicy.BEST_EFFORT,
        history=HistoryPolicy.KEEP_LAST,
        depth=1,
    )


class HcX1CameraAdapter(Node):
    """Optional relay for custom camera streams."""

    def __init__(self) -> None:
        super().__init__("hc_x1_camera_adapter")
        qos = camera_qos()

        custom_input = os.environ.get("HC_CUSTOM_CAMERA_INPUT", "").strip()
        custom_output = os.environ.get(
            "HC_CUSTOM_CAMERA_OUTPUT",
            "/observation/cameras/custom/color/compressed",
        ).strip()
        if custom_input:
            self._relay(
                custom_input,
                custom_output,
                "custom_camera_pub",
                qos,
            )

        self.get_logger().info(
            "HC X1 custom camera adapter ready"
        )

    def _relay(
        self,
        input_topic: str,
        output_topic: str,
        publisher_attribute: str,
        qos: QoSProfile,
    ) -> None:
        publisher = self.create_publisher(CompressedImage, output_topic, qos)
        setattr(self, publisher_attribute, publisher)
        self.create_subscription(
            CompressedImage,
            input_topic,
            publisher.publish,
            qos,
        )


def main() -> None:
    domain_id = int(os.environ.get("ROS_DOMAIN_ID", 13))
    rclpy.init(domain_id=domain_id)
    node = None
    try:
        node = HcX1CameraAdapter()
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
