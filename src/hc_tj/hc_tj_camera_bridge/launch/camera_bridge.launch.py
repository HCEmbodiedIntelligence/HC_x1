import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import LogInfo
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


def generate_launch_description():
    pkg_share = get_package_share_directory("hc_tj_camera_bridge")
    config_path = os.path.join(pkg_share, "config", "cameras.yaml")
    # Scope the transport profile to the high-bandwidth head image reader.
    # Inherit the unified robot FastDDS profile (~/shm_profile.xml) when
    # present so wired IP updates never require rebuilding this package.
    head_dds_profile = _resolve_head_dds_profile(pkg_share)
    domain_id = os.environ.get("ROS_DOMAIN_ID", "13")
    localhost_only = os.environ.get("ROS_LOCALHOST_ONLY", "0")
    head_video_only = os.environ.get(
        "HC_X1_HEAD_VIDEO_ONLY", "0"
    ).strip().lower() in {"1", "true", "yes", "on"}

    # 注: 不再单独启动 camera_driver，直接复用 /home/niic/Programs/ROS2_WS 外部看门狗驱动的话题
    head_compressor = Node(
        package="hc_tj_camera_bridge",
        executable="image_jpeg_compressor",
        name="camera_bridge_head",
        output="screen",
        parameters=[config_path],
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
        parameters=[config_path],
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
        parameters=[config_path],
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
        parameters=[config_path],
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

    return LaunchDescription(actions)
