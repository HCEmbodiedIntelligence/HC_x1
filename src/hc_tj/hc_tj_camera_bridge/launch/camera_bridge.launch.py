import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, LogInfo, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _resolve_head_dds_profile(pkg_share: str) -> str:
    explicit = os.environ.get("HC_X1_HEAD_CAMERA_DDS_PROFILE", "").strip()
    if explicit:
        return explicit
    inherited = os.environ.get("FASTRTPS_DEFAULT_PROFILES_FILE", "").strip()
    if inherited and os.path.isfile(inherited):
        return inherited
    home_profile = os.path.expanduser("~/shm_profile.xml")
    if os.path.isfile(home_profile):
        return home_profile
    return os.path.join(pkg_share, "config", "camera_bridge_transport.xml")


def _build_nodes(context):
    pkg_share = get_package_share_directory("hc_tj_camera_bridge")
    config_arg = LaunchConfiguration("config_file").perform(context).strip()
    config_path = config_arg if config_arg else os.path.join(pkg_share, "config", "cameras.yaml")
    common_config_path = os.path.join(os.path.dirname(os.path.abspath(config_path)), "common_cameras.yaml")
    if not os.path.isfile(common_config_path):
        common_config_path = os.path.join(pkg_share, "config", "common_cameras.yaml")
    param_files = (
        [common_config_path, config_path]
        if os.path.isfile(common_config_path) and os.path.abspath(common_config_path) != os.path.abspath(config_path)
        else [config_path]
    )
    enable_wrist = (
        LaunchConfiguration("enable_wrist_bridges").perform(context).strip().lower()
        in {"1", "true", "yes", "on"}
    )
    # Scope the transport profile to the high-bandwidth head image reader.
    # Inherit the unified robot FastDDS profile (~/shm_profile.xml) when
    # present so wired IP updates never require rebuilding this package.
    head_dds_profile = _resolve_head_dds_profile(pkg_share)
    domain_id = os.environ.get("ROS_DOMAIN_ID", "13")
    localhost_only = os.environ.get("ROS_LOCALHOST_ONLY", "0")
    head_video_only = os.environ.get(
        "HC_X1_HEAD_VIDEO_ONLY", "0"
    ).strip().lower() in {"1", "true", "yes", "on"}

    # 注: 不再单独启动 camera_driver，直接复用外部看门狗驱动的话题
    head_compressor = Node(
        package="hc_tj_camera_bridge",
        executable="image_jpeg_compressor",
        name="camera_bridge_head",
        output="screen",
        parameters=param_files,
        additional_env={
            "ROS_DOMAIN_ID": domain_id,
            "ROS_LOCALHOST_ONLY": localhost_only,
            "FASTRTPS_DEFAULT_PROFILES_FILE": head_dds_profile,
            "FASTDDS_DEFAULT_PROFILES_FILE": head_dds_profile,
        },
    )

    head_depth_relay = Node(
        package="hc_tj_camera_bridge",
        executable="depth_png_compressor",
        name="camera_bridge_head_depth",
        output="screen",
        parameters=param_files,
        additional_env={
            "ROS_DOMAIN_ID": domain_id,
            "ROS_LOCALHOST_ONLY": localhost_only,
            # Depth carries full 16-bit frames; use the same isolated large-image
            # transport as color instead of inheriting the legacy DDS defaults.
            "FASTRTPS_DEFAULT_PROFILES_FILE": head_dds_profile,
            "FASTDDS_DEFAULT_PROFILES_FILE": head_dds_profile,
        },
    )

    overhead_compressor = Node(
        package="hc_tj_camera_bridge",
        executable="image_jpeg_compressor",
        name="camera_bridge_overhead",
        output="screen",
        parameters=param_files,
        additional_env={
            "ROS_DOMAIN_ID": domain_id,
            "ROS_LOCALHOST_ONLY": localhost_only,
        },
    )

    head_calibration_bridge = Node(
        package="hc_tj_camera_bridge",
        executable="camera_calibration_json_bridge",
        name="camera_bridge_head_calibration",
        output="screen",
        parameters=param_files,
        additional_env={
            "ROS_DOMAIN_ID": domain_id,
            "ROS_LOCALHOST_ONLY": localhost_only,
        },
    )

    actions = [
        LogInfo(
            msg=[
                "[hc_tj_camera_bridge] ROS_DOMAIN_ID=",
                domain_id,
                ", ROS_LOCALHOST_ONLY=",
                localhost_only,
                ", config=",
                config_path,
            ]
        ),
        LogInfo(
            msg=(
                "[hc_tj_camera_bridge] reuse external camera_driver -> direct to "
                "/observation/cameras/head/color/compressed, /observation/cameras/head/depth/compressed, "
                "/observation/cameras/head/camera_info & base_link TransformStamped extrinsics"
            )
        ),
        head_compressor,
        overhead_compressor,
        head_calibration_bridge,
    ]

    if not head_video_only:
        actions.append(head_depth_relay)
    else:
        actions.append(
            LogInfo(
                msg=(
                    "[hc_tj_camera_bridge] HC_X1_HEAD_VIDEO_ONLY=1: "
                    "skip head depth PNG compression to prioritize color video"
                )
            )
        )

    if enable_wrist:
        for name, exe in (
            ("camera_bridge_left_wrist", "image_jpeg_compressor"),
            ("camera_bridge_right_wrist", "image_jpeg_compressor"),
        ):
            actions.append(
                Node(
                    package="hc_tj_camera_bridge",
                    executable=exe,
                    name=name,
                    output="screen",
                    parameters=param_files,
                    additional_env={
                        "ROS_DOMAIN_ID": domain_id,
                        "ROS_LOCALHOST_ONLY": localhost_only,
                        "FASTRTPS_DEFAULT_PROFILES_FILE": head_dds_profile,
                        "FASTDDS_DEFAULT_PROFILES_FILE": head_dds_profile,
                    },
                )
            )
        if not head_video_only:
            for name in ("camera_bridge_left_wrist_depth", "camera_bridge_right_wrist_depth"):
                actions.append(
                    Node(
                        package="hc_tj_camera_bridge",
                        executable="depth_png_compressor",
                        name=name,
                        output="screen",
                        parameters=param_files,
                        additional_env={
                            "ROS_DOMAIN_ID": domain_id,
                            "ROS_LOCALHOST_ONLY": localhost_only,
                            "FASTRTPS_DEFAULT_PROFILES_FILE": head_dds_profile,
                            "FASTDDS_DEFAULT_PROFILES_FILE": head_dds_profile,
                        },
                    )
                )

    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            "config_file",
            default_value="",
            description="可选相机配置 YAML 路径，默认 config/cameras.yaml",
        ),
        DeclareLaunchArgument(
            "enable_wrist_bridges",
            default_value="false",
            description="是否桥接左右腕 Orbbec /cameras/Aleft,Aright 相机（X1L 使用）",
        ),
        OpaqueFunction(function=_build_nodes),
    ])
