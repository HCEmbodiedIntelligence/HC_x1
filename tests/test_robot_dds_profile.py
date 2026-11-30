import importlib.util
from pathlib import Path
import subprocess
import tempfile
import unittest
import xml.etree.ElementTree as ET


ROOT = Path(__file__).resolve().parents[1]


def _load_module(name: str, path: Path):
    spec = importlib.util.spec_from_file_location(name, path)
    module = importlib.util.module_from_spec(spec)
    assert spec and spec.loader
    spec.loader.exec_module(module)
    return module


dds = _load_module("robot_dds_profile", ROOT / "scripts" / "robot_dds_profile.py")


class RobotDdsProfileTests(unittest.TestCase):
    def test_resolve_static_and_auto_wired_ip(self):
        with tempfile.TemporaryDirectory() as tmp:
            tmp_path = Path(tmp)
            env_file = tmp_path / "network.env"
            dds.write_network_env("192.168.8.7", env_file=env_file)

            # From file
            res = dds.resolve_robot_network(env={}, env_file=env_file)
            self.assertEqual(res["wired_ip"], "192.168.8.7")
            self.assertEqual(res["internal_ip"], "192.168.0.5")
            self.assertEqual(res["wired_mode"], "static")

            # Env overrides file
            res_env = dds.resolve_robot_network(
                env={"HC_ROBOT_WIRED_IP": "192.168.9.7"}, env_file=env_file
            )
            self.assertEqual(res_env["wired_ip"], "192.168.9.7")

            # Auto-detect from wired interface output
            sys_net = tmp_path / "sys_net"
            (sys_net / "eno1").mkdir(parents=True)
            (sys_net / "wlan0" / "wireless").mkdir(parents=True)

            dds.write_network_env("auto", env_file=env_file)
            addr_out = "2: eno1    inet 192.168.8.7/24 brd 192.168.8.255 scope global noprefixroute eno1\\       valid_lft forever preferred_lft forever\n"
            res_auto = dds.resolve_robot_network(
                env={},
                env_file=env_file,
                addr_output=addr_out,
                sys_class_net=sys_net,
            )
            self.assertEqual(res_auto["wired_ip"], "192.168.8.7")
            self.assertEqual(res_auto["wired_mode"], "auto")

            # Reject wireless interface in auto mode
            with self.assertRaises(RuntimeError):
                dds.detect_interface_ipv4(
                    "wlan0", addr_output=addr_out, sys_class_net=sys_net
                )

    def test_render_and_ensure_profile_xml(self):
        with tempfile.TemporaryDirectory() as tmp:
            tmp_path = Path(tmp)
            env_file = tmp_path / "network.env"
            out_xml = tmp_path / "shm_profile.xml"
            dds.write_network_env("192.168.8.7", env_file=env_file)

            rc = dds.main(
                ["ensure", "--output", str(out_xml), "--env-file", str(env_file)]
            )
            self.assertEqual(rc, 0)
            root = ET.fromstring(out_xml.read_text(encoding="utf-8"))
            ns = {"p": "http://www.eprosima.com/XMLSchemas/fastRTPS_Profiles"}
            addrs = [
                el.text for el in root.findall(".//p:interfaceWhiteList/p:address", ns)
            ]
            self.assertEqual(addrs, ["192.168.0.5", "192.168.8.7"])

    def test_shell_scripts_syntax(self):
        for rel in ("start.sh", "scripts/set_robot_network.sh"):
            subprocess.run(
                ["bash", "-n", str(ROOT / rel)],
                check=True,
                capture_output=True,
                text=True,
            )


if __name__ == "__main__":
    unittest.main()

