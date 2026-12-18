from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    enable_control_arg = DeclareLaunchArgument(
        "enable_control",
        default_value="true",
        description="Enable RS485 motor actuation (false = readonly feedback mode)",
    )
    vr_trigger_arg = DeclareLaunchArgument(
        "enable_vr_trigger_control",
        default_value="false",
        description="Use left/right VR middle (grip) triggers to control the corresponding hand",
    )
    vibration_feedback_arg = DeclareLaunchArgument(
        "enable_vibration_feedback",
        default_value="false",
        description="Enable synchronous tactile polling and vibration feedback publishing",
    )
    vibration_rate_arg = DeclareLaunchArgument(
        "vibration_rate_hz",
        default_value="10.0",
        description="Tactile vibration feedback publish rate in Hz when enabled",
    )
    hand_joint_state_rate_arg = DeclareLaunchArgument(
        "hand_joint_state_rate_hz",
        default_value="30.0",
        description="Actual hand joint state publish rate in Hz",
    )
    joint_command_timeout_arg = DeclareLaunchArgument(
        "joint_command_timeout_sec",
        default_value="0.5",
        description="Maximum age of each hand JointState command in seconds",
    )
    hardware_ready_timeout_arg = DeclareLaunchArgument(
        "hardware_ready_timeout_sec",
        default_value="0.5",
        description="Maximum age of the hardware ready heartbeat in seconds",
    )
    return LaunchDescription([
        enable_control_arg,
        vr_trigger_arg,
        vibration_feedback_arg,
        vibration_rate_arg,
        hand_joint_state_rate_arg,
        joint_command_timeout_arg,
        hardware_ready_timeout_arg,
        Node(
            package="omnihand_o10_rs485_bridge",
            executable="omnihand_o10_rs485_bridge_node",
            name="omnihand_o10_rs485_bridge",
            output="screen",
            parameters=[{
                "left_uart_port": "/dev/ttyTHS2",
                "right_uart_port": "/dev/ttyTHS0",
                "uart_baudrate": 460800,
                "hand_device_id": 1,
                "enable_left": True,
                "enable_right": True,
                "enable_control": ParameterValue(
                    LaunchConfiguration("enable_control"), value_type=bool
                ),
                "enable_vibration_feedback": ParameterValue(
                    LaunchConfiguration("enable_vibration_feedback"), value_type=bool
                ),
                "vibration_topic": "/observation/hands/vibration_feedback",
                "vibration_rate_hz": ParameterValue(
                    LaunchConfiguration("vibration_rate_hz"), value_type=float
                ),
                "hand_joint_state_topic": "/observation/hands/joint_states",
                "hand_joint_state_rate_hz": ParameterValue(
                    LaunchConfiguration("hand_joint_state_rate_hz"), value_type=float
                ),
                "hand_trigger_topic": "/observation/hands/triggers",
                "joint_command_timeout_sec": ParameterValue(
                    LaunchConfiguration("joint_command_timeout_sec"), value_type=float
                ),
                "hardware_ready_timeout_sec": ParameterValue(
                    LaunchConfiguration("hardware_ready_timeout_sec"), value_type=float
                ),
                "ignore_placeholder_finger_cmd": True,
                "placeholder_joint_threshold": 0.05,
                "enable_vr_trigger_control": ParameterValue(
                    LaunchConfiguration("enable_vr_trigger_control"), value_type=bool
                ),
                "vr_data_topic": "/control/vr/io_data",
                "vr_axis_min": 0.0,
                "vr_axis_max": 1.0,
                "vr_trigger_deadzone": 0.02,
                "vr_close_time_sec": 0.6,
                "vr_open_time_sec": 0.6,
                "vr_command_timeout_sec": 0.5,
            }],
        ),
    ])
