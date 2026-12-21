"""Exercise the built calibration bridge locally after sourcing its colcon install."""

import os
from pathlib import Path
import subprocess
import time

import pytest

CONFIG = Path(__file__).resolve().parents[1] / "src/hc_tj/hc_tj_camera_bridge/config"


@pytest.fixture
def bridge(request, monkeypatch, tmp_path):
    rclpy = pytest.importorskip("rclpy")
    index = pytest.importorskip("ament_index_python.packages")
    try:
        prefix = Path(index.get_package_prefix("hc_tj_camera_bridge"))
    except index.PackageNotFoundError:
        pytest.skip("Build and source hc_tj_camera_bridge for the ROS integration test")

    from camera_msgs.msg import CameraParameters
    from geometry_msgs.msg import TransformStamped
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.qos import DurabilityPolicy, QoSProfile
    from sensor_msgs.msg import CameraInfo, JointState

    # Keep synthetic joint feedback and all outputs off hardware topics.
    for key in ("FASTDDS_DEFAULT_PROFILES_FILE", "FASTRTPS_DEFAULT_PROFILES_FILE", "CYCLONEDDS_URI"):
        monkeypatch.delenv(key, raising=False)
    monkeypatch.setenv("ROS_LOCALHOST_ONLY", "1")
    monkeypatch.setenv("ROS_DOMAIN_ID", "218")
    monkeypatch.setenv("ROS_LOG_DIR", str(tmp_path))
    topic = f"/test_camera_{os.getpid()}_{request.param}"
    config = "cameras_x1l.yaml" if request.param == "x1l" else "cameras.yaml"
    cmd = [
        str(prefix / "lib/hc_tj_camera_bridge/camera_calibration_json_bridge"),
        "--ros-args", "-r", "__node:=camera_bridge_head_calibration",
        "--params-file", str(CONFIG / "common_cameras.yaml"), "--params-file", str(CONFIG / config),
        "-p", f"joint_state_topic:={topic}/joints", "-p", f"input_topic:={topic}/param",
        "-p", f"robot_extrinsics_topic:={topic}/pose", "-p", f"camera_info_topic:={topic}/info",
        "-p", "publish_wrist_extrinsics:=false", "-r", f"/tf_static:={topic}/tf_static",
        "-r", f"/cameras/Aleft/param:={topic}/left", "-r", f"/cameras/Aright/param:={topic}/right",
    ]
    context = rclpy.context.Context()
    rclpy.init(args=[], context=context)
    node = rclpy.create_node("camera_extrinsics_test", context=context)
    executor = SingleThreadedExecutor(context=context)
    executor.add_node(node)
    poses, infos = [], []
    node.create_subscription(TransformStamped, f"{topic}/pose", poses.append, 10)
    node.create_subscription(CameraInfo, f"{topic}/info", infos.append, 10)
    joints = node.create_publisher(JointState, f"{topic}/joints", 10)
    qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    params = node.create_publisher(CameraParameters, f"{topic}/param", qos)
    params.publish(CameraParameters(rgb_fx=400.0, rgb_fy=400.0))

    def observe(names, angles, stamp):
        msg = JointState(name=names, position=angles)
        msg.header.stamp.sec = stamp
        msg.header.stamp.nanosec = 123456789
        deadline = time.monotonic() + 6
        next_send = 0
        while time.monotonic() < deadline:
            assert process.poll() is None, "calibration bridge exited"
            if time.monotonic() >= next_send:
                joints.publish(msg)
                next_send = time.monotonic() + 0.05
            executor.spin_once(timeout_sec=0.05)
            if infos and poses and poses[-1].header.stamp == msg.header.stamp:
                assert infos[-1].header.frame_id == "eye_rgb_optical"
                assert poses[-1].header.frame_id == "base_link"
                return poses[-1]
        pytest.fail("Timed out waiting for matching calibration and pose")

    try:
        with subprocess.Popen(cmd) as process:
            try:
                yield observe
            finally:
                process.terminate()
    finally:
        executor.shutdown()
        node.destroy_node()
        context.shutdown()


def check_pose(pose, child, xyz, xyzw):
    assert pose.child_frame_id == child
    t, q = pose.transform.translation, pose.transform.rotation
    assert [t.x, t.y, t.z] == pytest.approx(xyz, abs=1e-8)
    # q and -q represent the same rotation.
    sign = 1 if q.w * xyzw[3] >= 0 else -1
    assert [q.x, q.y, q.z, q.w] == pytest.approx([sign * v for v in xyzw], abs=1e-8)


@pytest.mark.parametrize("bridge", ["x1l"], indirect=True)
def test_x1l_head_optical_axes(bridge):
    # Independent URDF reference, TBXJ_Link with X/Y reversed and Z unchanged.
    waist = ["JGJ_Joint", "QGJ_Joint", "YGJ_Joint", "QG_Joint"]
    check_pose(bridge(waist, [0.0] * 4, 1), "eye_rgb_optical",
               [0.1343135734, -0.0095624999, 1.5674354300],
               [-0.6123724357, 0.6123724357, -0.3535533906, 0.3535533906])
    # With both neck joints and a turned waist, rotating in the base frame fails.
    names = waist + ["JB_Joint", "TB_Joint"]
    check_pose(bridge(names, [-0.18, 0.39, -0.17, 0.11, 0.25, -0.21], 2), "eye_rgb_optical",
               [0.1553054813, 0.0025104914, 1.5642678809],
               [-0.6181387981, 0.5393110651, -0.3734003583, 0.4331514444])


@pytest.mark.parametrize("bridge", ["x1"], indirect=True)
def test_x1_keeps_camera_head(bridge):
    names = ["leg_1", "leg_2", "zhi", "head_1", "head_2"]
    check_pose(bridge(names, [-0.19, 0.41, -0.21, 0.22, -0.14], 1), "camera_head",
               [0.7450366979, 0.0432358362, 1.5576309539],
               [-0.7024481277, 0.5930235340, -0.2177235617, 0.3278508300])
