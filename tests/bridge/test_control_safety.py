"""Compile the bridge with in-memory I/O. Never load ROS or any device library."""
import os
from pathlib import Path
import re
import subprocess
import tempfile

import pytest
import yaml

from hc_x1.launch_config import resolve_smoothing

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
TJ = ROOT / "src/hc_tj"
BRIDGE = TJ / "hc_tj_marvin_bridge_cpp"
CONFIGS = sorted((TJ / "config").glob("hardware*.yaml"))


def bridge_source():
    """Exercise all translation units linked by the driver, including drag and homing."""
    cmake = (BRIDGE / "CMakeLists.txt").read_text()
    sources = re.search(r"add_library\(hc_tj_marvin_bridge_core\s+STATIC(?P<files>[^)]+)\)", cmake)
    assert sources is not None
    paths = re.findall(r"src/[a-z0-9_]+\.cpp", sources["files"])
    assert paths
    return "\n".join((BRIDGE / name).read_text() for name in ["src/marvin_feedback.hpp", *paths])


@pytest.mark.parametrize("config", CONFIGS, ids=lambda path: path.stem)
def test_startup_home_config_and_safety_guards(config):
    expected_auto_home = (config.stem == "hardware_x1l")
    assert yaml.safe_load(config.read_text()).get("auto_home_on_start") is expected_auto_home
    source = bridge_source()
    assert ".detach()" not in source
    node_cpp = (BRIDGE / "src/hc_tj_marvin_bridge_node.cpp").read_text()
    connect_body = node_cpp.split("bool HcTjMarvinBridgeNode::connect_robot()", 1)[1].split(
        "bool HcTjMarvinBridgeNode::setup_control_mode()", 1
    )[0]
    assert "OnClearErr_" not in connect_body
    assert "clear_errors_callback" not in connect_body


@pytest.fixture(scope="module")
def harness():
    # Keep the real method bodies. Replace the transport types and manually
    # schedule the Redis worker to make failure ordering deterministic.
    header = (BRIDGE / "include/hc_tj_marvin_bridge_cpp/hc_tj_marvin_bridge_node.hpp").read_text()
    source = bridge_source()
    code = header.replace(" private:", " public:") + "\n" + source
    code = re.sub(r'^#(?:pragma once|include [<"](?:rclcpp|std_msgs|std_srvs|sensor_msgs|geometry_msgs|sw/redis|ament_index_cpp|MarvinSDK|FxRobot|marvin_feedback|hc_tj_marvin_bridge_cpp/hc_tj_marvin_bridge_node).*?$)', '', code, flags=re.M)
    code = code.replace("  start_waist_thread();", "")
    code = code.replace("std::this_thread::sleep_for(std::chrono::milliseconds(ms));", "(void)ms;")
    with tempfile.TemporaryDirectory() as tmp:
        main = Path(tmp) / "bridge.cc"
        main.write_text('#include "fake_io.hpp"\n' + code + '\n#include "scenarios.hpp"\n')
        exe = Path(tmp) / "check"
        subprocess.run(["g++", "-std=c++17", "-pthread", *(["-DX1_ONLY"] if len(CONFIGS)==1 else []), "-I", str(HERE),
                        "-I", str(BRIDGE / "include"), "-idirafter", str(Path.home() / ".local/include"),
                        str(main), "-lyaml-cpp",
                        "-o", str(exe)], check=True)
        yield exe


@pytest.mark.parametrize("config", CONFIGS, ids=lambda path: path.stem)
@pytest.mark.parametrize("force_python", [False, True], ids=["cpp", "python"])
@pytest.mark.parametrize("case", ["startup", "startup_auto_home", "enable", "stop", "physical", "fault",
                                  "clear_fault_recover", "clear_fault_sticky_emcy", "nan",
                                  "stale", "missing", "channel", "target_loss", "timeout",
                                  "reset_stop", "reset_fault", "reset_timeout", "reset_success",
                                  "readonly", "frozen_arm", "failed_send",
                                  "drag_denied", "drag_not_ready", "drag_readonly", "drag_invalid",
                                  "drag_button", "drag_velocity", "drag_cross_guard", "drag_retry_guard",
                                  "drag_disable_retry", "drag_stage_failed", "drag_send_failed",
                                  "drag_exit_guard", "drag_estop", "drag_disable", "drag_anchor_failed",
                                  "drag_anchor_send_failed", "drag_anchor_busy", "drag_anchor_guard",
                                  "drag_anchor_and_other", "drag_async_enter", "drag_homing_guard"])
def test_control_safety(harness, config, case, force_python, tmp_path):
    effective, smoother = resolve_smoothing(config, tmp_path, force_python)
    assert (smoother is not None) == force_python
    backend = "python" if force_python else "cpp"
    subprocess.run([str(harness), str(effective), case, backend], check=True, timeout=5,
                   env={**os.environ, "MARVIN_SDK_PATH": str(ROOT / "vendor/marvin")})
