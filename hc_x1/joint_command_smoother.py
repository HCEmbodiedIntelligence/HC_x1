#!/usr/bin/env python3
"""Dedicated 100 Hz conditioner between standard HC commands and X1 drivers."""

from __future__ import annotations

import argparse
import math
import os
import sys
import time
from pathlib import Path

PROJECT_ROOT = Path(__file__).resolve().parents[1]
if str(PROJECT_ROOT) not in sys.path:
    sys.path.insert(0, str(PROJECT_ROOT))

import rclpy
import yaml
from rclpy.executors import ExternalShutdownException

try:
    from rclpy._rclpy_pybind11 import RCLError
except ImportError:
    RCLError = Exception
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool

from hc_x1.command_smoothing import (
    JointTrajectorySmoother,
    SmoothingLimits,
    command_stream_state,
    disabled_joints_for_launch,
)


def load_smoothing_config(path: str) -> dict:
    config_path = Path(path).expanduser().resolve()
    with config_path.open(encoding="utf-8") as stream:
        root = yaml.safe_load(stream) or {}
    control = root.get("control", {})
    config = control.get("command_smoothing", {})
    if not isinstance(config, dict):
        raise ValueError("control.command_smoothing must be an object")
    return config


def _valid_layout(message: JointState) -> bool:
    return (
        bool(message.name)
        and len(message.name) == len(message.position)
        and all(message.name)
        and len(set(message.name)) == len(message.name)
    )


class JointCommandSmootherNode(Node):
    def __init__(self, config_path: str, launch_args: list[str] | None = None):
        config = load_smoothing_config(config_path)
        super().__init__(str(config.get("node_name", "hc_x1_joint_command_smoother")))

        joint_groups = config.get("joint_groups", {})
        if not isinstance(joint_groups, dict):
            raise ValueError("command_smoothing.joint_groups must be an object")
        for group, names in joint_groups.items():
            if not isinstance(names, list) or not all(
                isinstance(name, str) and name for name in names
            ):
                raise ValueError(
                    f"command_smoothing.joint_groups.{group} must be a string list"
                )
        self.disabled_joint_names = disabled_joints_for_launch(
            launch_args or [], joint_groups
        )

        self.rate_hz = float(config.get("rate_hz", 100.0))
        self.input_timeout = float(config.get("input_timeout", 0.15))
        self.input_stop_timeout = float(config.get("input_stop_timeout", 0.35))
        self.feedback_timeout = float(config.get("feedback_timeout", 0.5))
        self.feedback_resync_threshold = float(
            config.get("feedback_resync_threshold", 0.5)
        )
        self.publisher_conflict_check_period = float(
            config.get("publisher_conflict_check_period", 0.5)
        )
        self.conflict_activity_timeout = float(
            config.get("conflict_activity_timeout", 0.25)
        )
        if not math.isfinite(self.rate_hz) or self.rate_hz <= 0.0:
            raise ValueError("command_smoothing.rate_hz must be positive")
        for key, value in (
            ("input_timeout", self.input_timeout),
            ("input_stop_timeout", self.input_stop_timeout),
            ("feedback_timeout", self.feedback_timeout),
            ("feedback_resync_threshold", self.feedback_resync_threshold),
            (
                "publisher_conflict_check_period",
                self.publisher_conflict_check_period,
            ),
            ("conflict_activity_timeout", self.conflict_activity_timeout),
        ):
            if not math.isfinite(value) or value <= 0.0:
                raise ValueError(f"command_smoothing.{key} must be positive")
        if self.input_stop_timeout <= self.input_timeout:
            raise ValueError(
                "command_smoothing.input_stop_timeout must be greater than input_timeout"
            )

        self.smoother = JointTrajectorySmoother(
            SmoothingLimits(
                time_constant=float(config.get("time_constant", 0.04)),
                max_velocity=float(config.get("max_velocity", 2.5)),
                max_acceleration=float(config.get("max_acceleration", 12.0)),
                deadband=float(config.get("deadband", 0.00015)),
            )
        )
        self.input_topic = str(config.get("input_topic", "/action/joint_states"))
        self.feedback_topic = str(
            config.get("feedback_topic", "/observation/joint_states")
        )
        self.output_topic = str(config.get("output_topic", "/control/joint_cmd"))
        self.conflict_activity_topic = str(
            config.get("conflict_activity_topic", "")
        )
        self.hardware_ready_topic = str(
            config.get("hardware_ready_topic", "/status/hardware/ready")
        )
        self.hardware_enable_topic = str(
            config.get("hardware_enable_topic", "/control/hardware/enabled")
        )
        self.emergency_stop_topic = str(
            config.get("emergency_stop_topic", "/control/emergency_stop")
        )
        allowed_publishers = config.get(
            "allowed_idle_output_publishers", ["robot_control_pid_node"]
        )
        if not isinstance(allowed_publishers, list) or not all(
            isinstance(name, str) and name.strip() for name in allowed_publishers
        ):
            raise ValueError(
                "command_smoothing.allowed_idle_output_publishers must be a string list"
            )
        self.allowed_idle_output_publishers = {
            name.strip().lstrip("/") for name in allowed_publishers
        }
        for key, topic in (
            ("input_topic", self.input_topic),
            ("feedback_topic", self.feedback_topic),
            ("output_topic", self.output_topic),
            ("hardware_ready_topic", self.hardware_ready_topic),
            ("hardware_enable_topic", self.hardware_enable_topic),
            ("emergency_stop_topic", self.emergency_stop_topic),
        ):
            if not topic.startswith("/"):
                raise ValueError(f"command_smoothing.{key} must start with /")
        if self.conflict_activity_topic and not self.conflict_activity_topic.startswith("/"):
            raise ValueError("command_smoothing.conflict_activity_topic must start with /")

        reliable_qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            history=HistoryPolicy.KEEP_LAST,
            depth=10,
        )
        # A delayed executor must not drain a backlog of obsolete setpoints.
        command_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE)
        self.publisher = self.create_publisher(
            JointState, self.output_topic, command_qos
        )
        self.create_subscription(
            JointState, self.input_topic, self._receive_target, command_qos
        )
        self.create_subscription(
            JointState,
            self.feedback_topic,
            self._feedback_callback,
            QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT),
        )
        if self.conflict_activity_topic:
            self.create_subscription(
                JointState,
                self.conflict_activity_topic,
                self._conflict_activity_callback,
                qos_profile_sensor_data,
            )
        self.create_subscription(
            Bool,
            self.hardware_ready_topic,
            self._hardware_ready_callback,
            reliable_qos,
        )
        self.create_subscription(
            Bool,
            self.hardware_enable_topic,
            self._hardware_enable_callback,
            reliable_qos,
        )
        self.create_subscription(
            Bool,
            self.emergency_stop_topic,
            self._emergency_stop_callback,
            reliable_qos,
        )

        self.hardware_ready = False
        self.hardware_enabled = False
        self.emergency_stopped = False
        self.target_names: list[str] = []
        self.target_positions: list[float] = []
        self.feedback: dict[str, float] = {}
        self.last_target_time = 0.0
        self.last_tick_time = time.monotonic()
        self.last_feedback_time = self.last_tick_time
        self.target_after = self.last_tick_time
        self.last_conflict_check_time = 0.0
        self.last_conflict_activity_time = 0.0
        self.foreign_output_publishers: list[str] = []
        self.output_conflicts: tuple[str, ...] = ()
        self.active = False
        self.holding_gap = False
        self.last_feedback_lag_log_time = 0.0
        self.timer = self.create_timer(1.0 / self.rate_hz, self._tick)
        limits = self.smoother.limits
        self.get_logger().info(
            "dedicated joint smoother ready: "
            f"{self.input_topic} -> {self.output_topic}, rate={self.rate_hz:.1f} Hz, "
            f"tau={limits.time_constant:.3f}s, velocity={limits.max_velocity:.2f} rad/s, "
            f"acceleration={limits.max_acceleration:.2f} rad/s^2"
        )
        if self.disabled_joint_names:
            self.get_logger().info(
                "read-only joints filtered from smoother targets: "
                + ", ".join(sorted(self.disabled_joint_names))
            )

    def _authorized(self) -> bool:
        return self.hardware_ready and self.hardware_enabled and not self.emergency_stopped

    def _clear_stream(self, *, clear_feedback: bool = True) -> None:
        self.active = False
        self.holding_gap = False
        self.smoother.clear()
        self.target_names = []
        self.target_positions = []
        self.last_target_time = 0.0
        self.target_after = time.monotonic()
        if clear_feedback:
            self.feedback = {}
            # Reject samples taken before the reset even if delivered later.
            self.last_feedback_time = self.target_after

    def _hardware_ready_callback(self, message: Bool) -> None:
        ready = bool(message.data)
        if ready != self.hardware_ready:
            # Ready is periodic device status, never permission to move.
            self.hardware_ready = ready
            self._clear_stream()

    def _hardware_enable_callback(self, message: Bool) -> None:
        enabled = bool(message.data)
        if enabled != self.hardware_enabled:
            self.hardware_enabled = enabled
            self._clear_stream()

    def _emergency_stop_callback(self, message: Bool) -> None:
        stopped = bool(message.data)
        if stopped:
            # Recovery publishes enable and release on separate topics. Both
            # must be received after this stop, in either order.
            self.hardware_enabled = False
            if not self.emergency_stopped:
                self.get_logger().warning("emergency stop: joint output disabled")
        if stopped or self.emergency_stopped:
            self.emergency_stopped = stopped
            self._clear_stream()

    def _target_callback(self, message: JointState) -> None:
        """Project one action onto motor joints. _receive_target gates ROS input."""
        self.target_names = []
        self.target_positions = []
        if (
            not self.hardware_ready
            or not _valid_layout(message)
            or any(math.isinf(value) for value in message.position)
        ):
            return
        disabled = getattr(self, "disabled_joint_names", ())
        for name, value in zip(message.name, message.position):
            if math.isnan(value) or name in ("R_ban", "L_ban") or name in disabled:
                continue
            self.target_names.append(name)
            self.target_positions.append(float(value))

    def _sample_time(self, message: JointState, now: float, timeout: float) -> float | None:
        """Account for transport delay once, then use only monotonic ages."""
        stamp = message.header.stamp
        stamp_ns = stamp.sec * 1_000_000_000 + stamp.nanosec
        if not stamp_ns:
            return now  # Unstamped legacy messages only have receipt time.
        latency = (self.get_clock().now().nanoseconds - stamp_ns) * 1e-9
        if not -0.05 <= latency <= timeout:
            return None
        return now - max(0.0, latency)

    def _receive_target(self, message: JointState) -> None:
        if not self._authorized() or self.output_conflicts:
            return
        now = time.monotonic()
        self._check_stream(now)
        if not self.feedback:
            # Do not queue a target for later execution when feedback returns.
            return
        sample = self._sample_time(message, now, self.input_timeout)
        if sample is None or sample < max(self.target_after, self.last_target_time):
            return
        self._target_callback(message)
        if not self.target_names or not all(name in self.feedback for name in self.target_names):
            self._clear_stream(clear_feedback=False)
            return
        self.last_target_time = sample
        self.smoother.retain(self.target_names)
        self.holding_gap = False

    def _feedback_callback(self, message: JointState) -> None:
        if not self._authorized() or self.output_conflicts:
            return
        now = time.monotonic()
        # An overdue feedback sample or target can be replaced before the
        # timer runs. Expire the old trajectory before overwriting either age.
        self._check_stream(now)
        if not _valid_layout(message):
            self._clear_stream()
            return
        sample = self._sample_time(message, now, self.feedback_timeout)
        if sample is None:
            self._clear_stream()
            return
        if sample < self.last_feedback_time:
            return
        values = {
            name: float(value) for name, value in zip(message.name, message.position)
            if name not in self.disabled_joint_names and math.isfinite(value)
        }
        if not all(name in values for name in self.target_names):
            self._clear_stream()
        if values.keys() - self.feedback.keys():
            # Delayed commands cannot be armed by feedback that first became
            # available after the command was created.
            self.target_after = now
        self.feedback = values
        self.last_feedback_time = sample

    def _conflict_activity_callback(self, _message: JointState) -> None:
        self.last_conflict_activity_time = time.monotonic()
        self._clear_stream()

    def _check_stream(self, now: float) -> None:
        """Apply timeouts on receipt and publication, including scheduler stalls."""
        if self.feedback and now - self.last_feedback_time > self.feedback_timeout:
            if self.target_names:
                self.get_logger().warning("joint feedback expired; dropped targets")
            self._clear_stream()
        if not self.target_names:
            return
        state = command_stream_state(
            now - self.last_target_time, self.input_timeout, self.input_stop_timeout
        )
        if state == "stop":
            self._clear_stream()
            self.get_logger().warning("joint command stream expired; stopped publishing")
        elif state == "hold" and not self.holding_gap:
            if not self.active or not all(
                name in self.smoother.positions for name in self.target_names
            ):
                # No output for this set of axes has been sent yet.
                self._clear_stream(clear_feedback=False)
                return
            self.smoother.hold()
            self.holding_gap = True
            self.get_logger().warning("joint command gap; holding last output")

    def _foreign_output_publishers(self) -> list[str]:
        publishers = self.get_publishers_info_by_topic(self.output_topic)
        own_namespace = self.get_namespace().rstrip("/")
        own_name = self.get_name()
        foreign = []
        for endpoint in publishers:
            namespace = endpoint.node_namespace.rstrip("/")
            if endpoint.node_name == own_name and namespace == own_namespace:
                continue
            if endpoint.node_name.lstrip("/") in self.allowed_idle_output_publishers:
                continue
            foreign.append(f"{endpoint.node_namespace}/{endpoint.node_name}")
        return sorted(set(name.replace("//", "/") for name in foreign))

    def _output_is_exclusive(self, now: float) -> bool:
        if (
            now - self.last_conflict_check_time
            >= self.publisher_conflict_check_period
        ):
            self.last_conflict_check_time = now
            self.foreign_output_publishers = self._foreign_output_publishers()

        conflicts = list(self.foreign_output_publishers)
        if (
            self.last_conflict_activity_time > 0.0
            and now - self.last_conflict_activity_time
            <= self.conflict_activity_timeout
        ):
            conflicts.append(f"active input {self.conflict_activity_topic}")
        current = tuple(conflicts)
        if current and not self.output_conflicts:
            self.get_logger().error(
                "joint command output blocked: competing IO control is active: "
                f"{', '.join(current)}"
            )
        elif not current and self.output_conflicts:
            self.get_logger().info(
                "joint command output is exclusive again; waiting for fresh target"
            )
        if current != self.output_conflicts:
            self._clear_stream()
        self.output_conflicts = current
        return not current

    def _tick(self) -> None:
        if not self._authorized() or not self._output_is_exclusive(time.monotonic()):
            return

        # Graph discovery can take time. Recheck input ages after the query.
        now = time.monotonic()
        elapsed = now - self.last_tick_time
        self.last_tick_time = now
        dt = min(max(elapsed, 0.002), 0.03)
        self._check_stream(now)
        if not self.target_names:
            return
        if not all(name in self.feedback for name in self.target_names):
            self._clear_stream()
            return

        if self.holding_gap:
            positions = [self.smoother.positions[name] for name in self.target_names]
        else:
            if not self.active:
                dt = min(dt, 1.0 / self.rate_hz)
                self.smoother.reset(
                    self.target_names, self.target_positions, feedback=self.feedback
                )
                self.active = True
            elif now - self.last_feedback_lag_log_time >= 1.0:
                divergent = self.smoother.divergent_joints(
                    self.target_names, self.feedback, self.feedback_resync_threshold
                )
                if divergent:
                    self.last_feedback_lag_log_time = now
                    self.get_logger().warning(
                        "feedback tracking lag detected; active trajectory kept continuous: "
                        + ", ".join(divergent)
                    )

            positions, _velocities = self.smoother.step(
                self.target_names, self.target_positions, dt, feedback=self.feedback
            )
        output = JointState()
        output.header.stamp = self.get_clock().now().to_msg()
        output.name = list(self.target_names)
        output.position = positions
        self.publisher.publish(output)


def default_config() -> str:
    return str(PROJECT_ROOT / "config" / "x1_hardware.yaml")


def main() -> None:
    parser = argparse.ArgumentParser(description="Fixed-rate HC joint command smoother")
    parser.add_argument("--config", default=default_config())
    parser.add_argument("--launch-arg", action="append", default=[])
    arguments = parser.parse_args()
    domain_id = int(os.environ.get("ROS_DOMAIN_ID", 14))
    rclpy.init(args=[], domain_id=domain_id)
    node = None
    try:
        node = JointCommandSmootherNode(arguments.config, arguments.launch_arg)
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException, RCLError):
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
