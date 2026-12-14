"""Drive the real base callbacks with an in-memory Redis, clock and subscriptions."""

import importlib.util
import json
import math
from pathlib import Path
import sys
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch


BRIDGE = (Path(__file__).resolve().parents[1] / "src/hc_tj/hc_tj_body_bridge"
          / "hc_tj_body_bridge/chassis_bridge_node.py")
READY = "/status/hardware/ready"
STOP = "/control/emergency_stop"
ENABLE = "/control/hardware/enabled"
BASE = "/action/base/command"
ZERO = (0.0, 0.0, 0.0)


class FakeNode:
    def __init__(self, name):
        self.subscribers = {}
        self.parameters = dict(self.overrides)

    def declare_parameter(self, key, default):
        self.parameters.setdefault(key, default)

    def get_parameter(self, key):
        value = self.parameters[key]
        return SimpleNamespace(get_parameter_value=lambda: SimpleNamespace(
            string_value=value, integer_value=value, double_value=value, bool_value=value))

    def create_subscription(self, message_type, topic, callback, depth):
        self.subscribers[topic] = callback

    def create_publisher(self, *args):
        return Mock()

    def create_timer(self, *args):
        return Mock()

    def get_logger(self):
        return Mock()

    def destroy_node(self):
        return True


def make_node(**parameters):
    spec = importlib.util.spec_from_file_location("offline_chassis", BRIDGE)
    module = importlib.util.module_from_spec(spec)
    fake_imports = {
        "rclpy": Mock(), "rclpy.node": SimpleNamespace(Node=FakeNode),
        "std_msgs": Mock(), "std_msgs.msg": Mock(), "redis": Mock(),
        "redis.retry": Mock(), "redis.backoff": Mock(),
    }
    with patch.dict(sys.modules, fake_imports):
        spec.loader.exec_module(module)
    module.threading = Mock()  # Never start the polling thread.
    module.time = Mock()
    module.time.time.return_value = 1000
    module.time.monotonic.return_value = 1.0
    module.ChassisBridgeNode.overrides = parameters
    node = module.ChassisBridgeNode()
    node.redis_options = fake_imports["redis"].Redis.call_args_list[0].kwargs
    return node, module.time.monotonic


class BaseSafetyTests(unittest.TestCase):
    def setUp(self):
        self.node, self.now = make_node()
        self.write = self.node.redis_client.set

    def command(self, data):
        self.node.subscribers[BASE](SimpleNamespace(data=data))

    def stop(self, active):
        self.assertIn(STOP, self.node.subscribers)
        self.node.subscribers[STOP](SimpleNamespace(data=active))

    def enable(self, active):
        self.assertIn(ENABLE, self.node.subscribers)
        self.node.subscribers[ENABLE](SimpleNamespace(data=active))

    def ready(self, active):
        self.assertIn(READY, self.node.subscribers)
        self.node.subscribers[READY](SimpleNamespace(data=active))

    def latest(self):
        key, payload = self.write.call_args.args
        self.assertEqual(key, "taskGroupCmd")
        speed = json.loads(payload)["speed"]
        return speed["vx"], speed["vy"], speed["vw"]

    def test_velocity_order_clipping_legacy_and_timeout(self):
        self.ready(True)
        self.enable(True)
        self.command([0.8, -0.7, 0.04])
        self.assertEqual(self.node.compute_velocity(), (-0.1, 0.04, 0.2))
        self.command([-0.1, 0.05])
        self.assertEqual(self.node.compute_velocity(), (0.05, 0.0, -0.1))
        self.now.return_value += 0.26
        self.node.command_timer_callback()
        self.assertEqual(self.latest(), ZERO)
        self.command([0.1, 0.02])
        self.assertEqual(self.node.compute_velocity(), (0.02, 0.0, 0.1))

    def test_bad_input_immediately_cancels_valid_target(self):
        self.ready(True)
        self.enable(True)
        bad = [[], [0.1], [0.1] * 4, ["bad", 0.2], [None, 0.3]]
        for value in (math.nan, math.inf, -math.inf):
            for i in range(3):
                data = [0.1] * 3
                data[i] = value
                bad.append(data)
        for data in bad:
            with self.subTest(data=data):
                self.command([0.2, 0.1, -0.1])
                self.assertNotEqual(self.node.compute_velocity(), ZERO)
                self.write.reset_mock()
                self.command(data)
                self.assertEqual(self.node.compute_velocity(), ZERO)
                self.write.assert_called_once()
                self.assertEqual(self.latest(), ZERO)
                self.node.command_timer_callback()
                self.assertEqual(self.latest(), ZERO)

    def test_ready_loss_clears_target_and_requires_fresh_command(self):
        self.enable(True)
        self.command([0.1, 0.1])
        self.assertEqual(self.node.compute_velocity(), ZERO)
        self.ready(True)
        self.assertEqual(self.node.compute_velocity(), ZERO)
        self.command([0.1, 0.1])
        self.assertNotEqual(self.node.compute_velocity(), ZERO)
        self.ready(False)
        self.assertEqual(self.latest(), ZERO)
        self.command([0.1, 0.1])
        self.ready(True)
        self.assertEqual(self.node.compute_velocity(), ZERO)
        self.command([0.1, 0.1])
        self.assertNotEqual(self.node.compute_velocity(), ZERO)
        self.now.return_value += 0.51
        self.command([0.1, 0.1])  # Commands alone cannot refresh the ready heartbeat.
        self.assertEqual(self.node.compute_velocity(), ZERO)
        self.ready(True)
        self.assertEqual(self.node.compute_velocity(), ZERO)
        self.command([0.1, 0.1])
        self.assertNotEqual(self.node.compute_velocity(), ZERO)

    def test_enable_required_on_start_and_after_disable(self):
        self.ready(True)
        self.command([0.2, 0.1])
        self.assertEqual(self.node.compute_velocity(), ZERO)
        self.enable(True)
        self.assertEqual(self.node.compute_velocity(), ZERO)
        self.command([0.2, 0.1])
        self.assertNotEqual(self.node.compute_velocity(), ZERO)
        self.enable(False)
        self.assertEqual(self.latest(), ZERO)
        self.command([0.2, 0.1])
        self.enable(True)
        self.assertEqual(self.node.compute_velocity(), ZERO)

    def test_enable_before_reset_never_arms_while_stopped(self):
        self.ready(True)
        self.stop(True)
        self.enable(True)
        self.command([0.2, 0.1])
        self.assertEqual(self.node.compute_velocity(), ZERO)
        self.stop(False)
        self.assertEqual(self.node.compute_velocity(), ZERO)
        self.command([0.2, 0.1])
        self.assertNotEqual(self.node.compute_velocity(), ZERO)

    def test_stop_blocks_commands_until_explicit_reset_and_new_command(self):
        self.ready(True)
        self.enable(True)
        self.command([0.1, 0.1])
        self.assertNotEqual(self.node.compute_velocity(), ZERO)
        self.stop(True)
        self.assertEqual(self.latest(), ZERO)
        self.command([0.2, 0.1])
        self.node.command_timer_callback()
        self.assertEqual(self.latest(), ZERO)
        self.stop(False)
        self.command([0.2, 0.1])
        self.assertEqual(self.node.compute_velocity(), ZERO)
        self.enable(True)
        self.node.command_timer_callback()
        self.assertEqual(self.latest(), ZERO)
        self.command([0.1, -0.05])
        self.assertEqual(self.node.compute_velocity(), (-0.05, 0.0, 0.1))

    def test_read_only_never_writes(self):
        node, _ = make_node(enable_control=False)
        self.assertFalse(node.subscribers)
        node.command_timer_callback()
        node.destroy_node()
        node.redis_client.set.assert_not_called()

    def test_redis_command_wait_limited_and_retries_disabled(self):
        options = self.node.redis_options
        self.assertLessEqual(options["socket_timeout"], self.node.command_interval_sec)
        self.assertLessEqual(options["socket_connect_timeout"], self.node.command_interval_sec)
        self.assertIn("retry", options)

    def test_shutdown_stops_before_waiting_for_state_thread(self):
        self.ready(True)
        self.enable(True)
        self.command([0.2, 0.1])
        self.node.command_timer_callback()
        self.assertNotEqual(self.latest(), ZERO)
        self.node.state_thread.join.side_effect = lambda **kwargs: self.assertEqual(self.latest(), ZERO)
        self.node.destroy_node()
        self.assertEqual(self.latest(), ZERO)

    def test_invalid_parameters_fail_closed_before_polling(self):
        for options in (dict(command_timeout_sec=math.inf), dict(max_vx=-0.1),
                        dict(angular_gain=math.nan), dict(command_interval_sec=0.0)):
            with self.subTest(options=options), self.assertRaises(ValueError):
                make_node(**options)
