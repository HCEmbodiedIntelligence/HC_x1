"""Compile the bridge with in-memory I/O. Never load ROS or any device library."""
import os
from pathlib import Path
import re
import subprocess
import tempfile

import pytest
import yaml

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
TJ = ROOT / "src/hc_tj"
BRIDGE = TJ / "hc_tj_marvin_bridge_cpp"
CONFIGS = sorted((TJ / "config").glob("hardware*.yaml"))


@pytest.mark.parametrize("config", CONFIGS, ids=lambda path: path.stem)
def test_startup_home_config_and_safety_guards(config):
    expected_auto_home = (config.stem == "hardware_x1l")
    assert yaml.safe_load(config.read_text()).get("auto_home_on_start") is expected_auto_home
    source = (BRIDGE / "src/hc_tj_marvin_bridge_node.cpp").read_text()
    assert ".detach()" not in source
    assert "OnClearErr_" not in source


@pytest.fixture(scope="module")
def harness():
    # Keep the real method bodies. Replace the transport types and manually
    # schedule the Redis worker to make failure ordering deterministic.
    header = (BRIDGE / "include/hc_tj_marvin_bridge_cpp/hc_tj_marvin_bridge_node.hpp").read_text()
    source = (BRIDGE / "src/hc_tj_marvin_bridge_node.cpp").read_text()
    code = header.replace(" private:", " public:") + "\n" + source
    code = re.sub(r'^#(?:pragma once|include [<"](?:rclcpp|std_msgs|std_srvs|sensor_msgs|geometry_msgs|sw/redis|ament_index_cpp|MarvinSDK|FxRobot|hc_tj_marvin_bridge_cpp/hc_tj_marvin_bridge_node).*?$)', '', code, flags=re.M)
    code = code.replace("  start_waist_thread();", "")
    code = code.replace("std::this_thread::sleep_for(std::chrono::milliseconds(ms));", "(void)ms;")
    with tempfile.TemporaryDirectory() as tmp:
        main = Path(tmp) / "bridge.cc"
        main.write_text('#include "fake_io.hpp"\n' + code + '\n#include "scenarios.hpp"\n')
        exe = Path(tmp) / "check"
        subprocess.run(["g++", "-std=c++17", "-pthread", *(["-DX1_ONLY"] if len(CONFIGS)==1 else []), "-I", str(HERE),
                        "-I", str(BRIDGE / "include"), str(main), "-lyaml-cpp",
                        "-o", str(exe)], check=True)
        yield exe


@pytest.mark.parametrize("config", CONFIGS, ids=lambda path: path.stem)
@pytest.mark.parametrize("case", ["startup", "startup_auto_home", "enable", "stop", "physical", "fault", "nan",
                                  "stale", "missing", "channel", "target_loss", "timeout",
                                  "reset_stop", "reset_fault", "reset_timeout", "reset_success",
                                  "readonly", "frozen_arm", "failed_send"])
def test_control_safety(harness, config, case):
    subprocess.run([str(harness), str(config), case], check=True, timeout=5,
                   env={**os.environ, "MARVIN_SDK_PATH": str(ROOT / "vendor/marvin")})
