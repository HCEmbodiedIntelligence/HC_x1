"""Compile the actual bridge with stand-ins for ROS and the hand SDK."""

from pathlib import Path
import subprocess
import tempfile
import unittest


PKG = Path(__file__).resolve().parents[1] / "src/omnihand_o10_rs485_bridge"


class HandBridgeTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        tmp = tempfile.TemporaryDirectory()
        cls.addClassCleanup(tmp.cleanup)
        root = Path(tmp.name)
        for header in (
            "rclcpp/rclcpp.hpp", "sensor_msgs/msg/joint_state.hpp",
            "geometry_msgs/msg/pose_array.hpp", "io_msgs2/msg/vr_data.hpp",
            "std_msgs/msg/bool.hpp", "std_msgs/msg/float64_multi_array.hpp",
            "omnihand/omnihand_2025.h",
            "omnihand/kinematics/omnihand_2025/omnihand_2025_solver.h",
        ):
            path = root / header
            path.parent.mkdir(exist_ok=True, parents=True)
            path.touch()
        cls.binary = root / "test_hand_safety"
        subprocess.run([
            "g++", "-std=c++17", "-I", root, "-I", PKG / "include",
            "-include", PKG / "test/offline_bridge_stubs.hpp",
            PKG / "src/omnihand_o10_rs485_bridge_node.cpp",
            PKG / "test/test_hand_safety.cpp", "-o", cls.binary,
        ], check=True)

    def scenario(self, name):
        result = subprocess.run([self.binary, name], capture_output=True, text=True)
        self.assertEqual(result.returncode, 0, result.stderr)

    def test_startup_and_feedback(self):
        self.scenario("startup")

    def test_independent_timeouts(self):
        self.scenario("timeout")

    def test_invalid_timeout(self):
        self.scenario("invalid_timeout")

    def test_invalid_commands(self):
        self.scenario("invalid")

    def test_stop_rearm_disable(self):
        self.scenario("stop")

    def test_ready_loss_and_timeout(self):
        self.scenario("ready")

    def test_vr_stop(self):
        self.scenario("vr")
