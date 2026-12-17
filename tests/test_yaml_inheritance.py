"""Verify base_config YAML inheritance & common_cameras.yaml parity across X1 and X1L."""

from __future__ import annotations

from pathlib import Path
import yaml

from hc_x1.yaml_loader import deep_merge_yaml_maps, load_yaml_with_base

ROOT = Path(__file__).resolve().parents[1]


def test_hardware_and_smoother_base_inheritance_completeness() -> None:
    hw_x1 = load_yaml_with_base(ROOT / "src/hc_tj/config/hardware.yaml")
    hw_x1l = load_yaml_with_base(ROOT / "src/hc_tj/config/hardware_x1l.yaml")

    assert hw_x1["robot_name"] == "hc_tj"
    assert hw_x1l["robot_name"] == "hc_tj_x1l"
    assert hw_x1["auto_home_on_start"] is False
    assert hw_x1l["auto_home_on_start"] is True
    assert hw_x1["command_smoothing"] == hw_x1l["command_smoothing"]
    assert hw_x1["all_joint_names"] == hw_x1l["all_joint_names"]
    assert len(hw_x1["all_joint_names"]) == 14
    assert hw_x1["waist"]["joints"] == ["leg_1", "leg_2", "zhi"]
    assert "joints" not in hw_x1l["waist"]
    assert len(hw_x1l["waist"]["channels"]) == 2

    sm_x1 = load_yaml_with_base(ROOT / "config/x1_hardware.yaml")["control"]["command_smoothing"]
    sm_x1l = load_yaml_with_base(ROOT / "config/x1l_hardware.yaml")["control"]["command_smoothing"]
    assert sm_x1["rate_hz"] == sm_x1l["rate_hz"] == 100.0
    assert sm_x1["joint_groups"]["waist"] == ["leg_1", "leg_2", "zhi"]
    assert sm_x1l["joint_groups"]["waist"] == ["JGJ_Joint", "QGJ_Joint", "YGJ_Joint", "QG_Joint"]
    assert sm_x1["joint_groups"]["left_arm"] == sm_x1l["joint_groups"]["left_arm"]


def test_common_cameras_merge_parity() -> None:
    cam_dir = ROOT / "src/hc_tj/hc_tj_camera_bridge/config"
    common = yaml.safe_load((cam_dir / "common_cameras.yaml").read_text(encoding="utf-8"))
    x1 = deep_merge_yaml_maps(common, yaml.safe_load((cam_dir / "cameras.yaml").read_text(encoding="utf-8")))
    x1l = deep_merge_yaml_maps(common, yaml.safe_load((cam_dir / "cameras_x1l.yaml").read_text(encoding="utf-8")))

    assert x1["camera_bridge_head_calibration"]["ros__parameters"]["publish_robot_static_tf"] is True
    assert x1l["camera_bridge_head_calibration"]["ros__parameters"]["publish_robot_static_tf"] is False
    assert x1l["camera_bridge_head_calibration"]["ros__parameters"]["publish_rate_hz"] == 100.0
    assert x1l["camera_bridge_head"]["ros__parameters"]["jpeg_quality"] == 80
    assert "camera_bridge_left_wrist" in x1l
    assert "camera_bridge_right_wrist_depth" in x1l
