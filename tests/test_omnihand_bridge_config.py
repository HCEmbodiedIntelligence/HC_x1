import importlib.util
from pathlib import Path
import unittest


ROOT = Path(__file__).resolve().parents[1]
LAUNCH_PATH = (
    ROOT
    / "src/omnihand_o10_rs485_bridge/launch/omnihand_o10_rs485_bridge.launch.py"
)
NODE_CPP_PATH = (
    ROOT
    / "src/omnihand_o10_rs485_bridge/src/omnihand_o10_rs485_bridge_node.cpp"
)
NODE_HPP_PATH = (
    ROOT
    / "src/omnihand_o10_rs485_bridge/include/omnihand_o10_rs485_bridge/omnihand_o10_rs485_bridge_node.hpp"
)


class OmniHandBridgeConfigTests(unittest.TestCase):
    def test_node_source_defaults_to_30hz_hands_and_tactile_disabled(self):
        cpp = NODE_CPP_PATH.read_text(encoding="utf-8")
        hpp = NODE_HPP_PATH.read_text(encoding="utf-8")

        self.assertIn('declare_parameter<bool>("enable_vibration_feedback", false)', cpp)
        self.assertIn('declare_parameter<double>("hand_joint_state_rate_hz", 30.0)', cpp)
        self.assertIn('declare_parameter<bool>("use_binary_gripper", true)', cpp)
        self.assertIn("updateFingerDirectionsFromGripperJointState", cpp)
        self.assertNotIn("updateFingerDirectionsFromJointState", cpp)
        self.assertIn("bool enable_vibration_feedback_{false};", hpp)
        self.assertIn("double hand_joint_state_rate_hz_{30.0};", hpp)
        self.assertIn("bool use_binary_gripper_{true};", hpp)

    def test_launch_file_declares_tactile_off_and_30hz_hand_state_defaults(self):
        try:
            import launch
            from launch.actions import DeclareLaunchArgument
            from launch_ros.actions import Node
        except ImportError:
            self.skipTest("ROS 2 launch packages are unavailable in this Python environment")

        spec = importlib.util.spec_from_file_location("omnihand_launch", LAUNCH_PATH)
        module = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(module)
        ld = module.generate_launch_description()

        declared = {}
        nodes = []
        for entity in ld.entities:
            if isinstance(entity, DeclareLaunchArgument):
                context = launch.LaunchContext()
                default_val = "".join(
                    part.perform(context) for part in (entity.default_value or [])
                )
                declared[entity.name] = default_val
            elif isinstance(entity, Node):
                nodes.append(entity)

        self.assertEqual(declared["enable_vibration_feedback"], "false")
        self.assertEqual(declared["hand_joint_state_rate_hz"], "30.0")
        self.assertEqual(declared["vibration_rate_hz"], "10.0")
        self.assertEqual(declared["enable_vr_trigger_control"], "false")
        self.assertEqual(declared["use_binary_gripper"], "true")
        self.assertEqual(len(nodes), 1)


if __name__ == "__main__":
    unittest.main()
