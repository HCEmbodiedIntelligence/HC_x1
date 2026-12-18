"""Offline launcher configuration checks. No launcher, ROS node or driver is run."""

from pathlib import Path
import subprocess

import pytest
import yaml

from hc_x1.launch_config import resolve_smoothing
from hc_x1.startup_check import expected_joints
from hc_x1.yaml_loader import load_yaml_with_base


ROOT = Path(__file__).resolve().parents[1]
HARDWARE = ROOT / "src/hc_tj/config"
X1L = HARDWARE / "hardware_x1l.yaml"


@pytest.mark.parametrize("source", [X1L, HARDWARE / "hardware.yaml"])
def test_default_has_one_cpp_smoother(source, tmp_path):
    driver, python = resolve_smoothing(source, tmp_path)
    assert driver == source
    assert load_yaml_with_base(driver)["command_smoothing"]["enabled"] is True
    assert python is None
    assert not list(tmp_path.iterdir())


@pytest.mark.parametrize(
    "source,profile,count", [(X1L, "x1l", 18), (HARDWARE / "hardware.yaml", "x1", 17)]
)
def test_force_python_overrides_only_internal_filter(source, profile, count, tmp_path):
    original = load_yaml_with_base(source)
    driver, python = resolve_smoothing(source, tmp_path, force_python=True)
    assert driver.parent == tmp_path
    assert python == ROOT / "config" / f"{profile}_hardware.yaml"
    effective = load_yaml_with_base(driver)
    assert load_yaml_with_base(source) == original
    original["command_smoothing"]["enabled"] = False
    assert effective == original
    smoother = load_yaml_with_base(python)["control"]["command_smoothing"]
    assert smoother["input_topic"] == "/action/joint_states"
    assert smoother["output_topic"] == "/control/joint_cmd"
    assert len(expected_joints(effective, [])) == count
    assert set(smoother["joint_groups"]["waist"]) == expected_joints(effective, ["arms:=false"])


def test_explicit_disabled_config_preserved(tmp_path):
    custom = tmp_path / "custom driver.yaml"
    custom.write_text(yaml.safe_dump({
        "base_config": str(X1L),
        "command_smoothing": {"enabled": False},
        "auto_home_on_start": False,
    }))
    driver, python = resolve_smoothing(custom, tmp_path)
    assert driver == custom
    assert python.name == "x1l_hardware.yaml"
    assert load_yaml_with_base(driver)["auto_home_on_start"] is False


@pytest.mark.parametrize("invalid", [
    {"command_smoothing": {"enabled": "false"}},
    {"robot_name": "hc_tj"},
    {"robot_name": "other"},
])
def test_bad_backend_or_mismatched_waist_rejected(invalid, tmp_path):
    custom = tmp_path / "invalid.yaml"
    custom.write_text(yaml.safe_dump({"base_config": str(X1L), **invalid}))
    with pytest.raises(ValueError):
        resolve_smoothing(custom, tmp_path, force_python=True)
    assert list(tmp_path.iterdir()) == [custom]


def test_launcher_selects_one_configuration_before_preparing_hardware():
    script = (ROOT / "start.sh").read_text()
    selection = script.index("-m hc_x1.launch_config")
    assert selection < script.index("--prepare-only") < script.index("run_hc_tj.sh")
    assert 'hardware_config:=*) HARDWARE_CFG=' in script
    assert '"hardware_config:=${HARDWARE_CFG}"' in script
    assert '--hardware-config "${HARDWARE_CFG}"' in script
    assert '--config "${PYTHON_SMOOTHER_CFG}"' in script
    for name in ("start.sh", "check.sh"):
        assert "hc_x1l_configure_control_env" in (ROOT / name).read_text()


def _control_env(tmp_path, camera_enabled=False, **extra):
    # Only source the environment helper, in an isolated process with no ROS setup.
    return subprocess.run(
        ["/bin/bash", "-euc", """
source "$1"
hc_x1l_configure_control_env "$2"
printf '%s\\n' "$ROS_DOMAIN_ID" "$ROS_LOCALHOST_ONLY" "$RMW_IMPLEMENTATION" \\
    "${CYCLONEDDS_URI:-}" "${FASTRTPS_DEFAULT_PROFILES_FILE:-}" "${FASTDDS_DEFAULT_PROFILES_FILE:-}"
""", "test", str(ROOT / "scripts/x1l_ros_env.sh"), str(camera_enabled).lower()],
        env={"HOME": str(tmp_path), "ROS_LOCALHOST_ONLY": "1", **extra},
        text=True, capture_output=True,
    )


def test_default_control_domain_ignores_camera_environment(tmp_path):
    result = _control_env(tmp_path, HC_X1_PROFILE="x1l", ROS_DOMAIN_ID="21", RMW_IMPLEMENTATION="rmw_cyclonedds_cpp",
                          CYCLONEDDS_URI="file:///camera.xml", FASTDDS_DEFAULT_PROFILES_FILE="control.xml")
    assert result.returncode == 0, result.stderr
    assert result.stdout.splitlines() == ["0", "1", "rmw_fastrtps_cpp", "", "control.xml", "control.xml"]


def test_explicit_control_environment_kept(tmp_path):
    result = _control_env(tmp_path, HC_X1_PROFILE="x1l", ROS_DOMAIN_ID="21", HC_X1_ROS_DOMAIN_ID="215",
                          HC_X1_RMW_IMPLEMENTATION="rmw_cyclonedds_cpp", CYCLONEDDS_URI="file:///control.xml")
    assert result.returncode == 0, result.stderr
    assert result.stdout.splitlines()[:4] == ["215", "1", "rmw_cyclonedds_cpp", "file:///control.xml"]


@pytest.mark.parametrize("domain", ["bad", "233", "-1"])
def test_invalid_control_domain_rejected(tmp_path, domain):
    assert _control_env(tmp_path, HC_X1_ROS_DOMAIN_ID=domain).returncode == 2


def test_camera_domain_collision_guard_only_applies_when_enabled(tmp_path):
    env = {"HC_X1_PROFILE": "x1l", "HC_X1_ROS_DOMAIN_ID": "21", "HC_X1L_CAMERA_DOMAIN_ID": "021"}
    assert _control_env(tmp_path, camera_enabled=True, **env).returncode == 2
    assert _control_env(tmp_path, camera_enabled=False, **env).returncode == 0


def test_x1_profile_defaults_domain_13_and_skips_domain21_guard(tmp_path):
    result = _control_env(tmp_path, camera_enabled=True)
    assert result.returncode == 0, result.stderr
    assert result.stdout.splitlines()[:3] == ["13", "1", "rmw_fastrtps_cpp"]

    no_collision = _control_env(
        tmp_path,
        camera_enabled=True,
        HC_X1_ROS_DOMAIN_ID="21",
        HC_X1L_CAMERA_DOMAIN_ID="21",
    )
    assert no_collision.returncode == 0, no_collision.stderr
    assert no_collision.stdout.splitlines()[:3] == ["21", "1", "rmw_fastrtps_cpp"]


def test_invalid_profile_rejected(tmp_path):
    res = _control_env(tmp_path, HC_X1_PROFILE="invalid")
    assert res.returncode == 2
