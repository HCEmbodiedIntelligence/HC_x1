#!/usr/bin/env python3
"""Single-parameter wired network & FastDDS profile manager for HC_X1 robots.

Reads ``~/.config/hc_robot/network.env`` (or environment overrides) and keeps
``~/shm_profile.xml`` aligned with the robot's internal wired IP (``192.168.0.5``)
and external inference/router wired IP (explicit ``HC_ROBOT_WIRED_IP`` or
auto-detected from ``HC_ROBOT_WIRED_IFACE``, default ``eno1``).
"""

from __future__ import annotations

import argparse
import ipaddress
import os
from pathlib import Path
import re
import shlex
import subprocess
import sys
import tempfile
from typing import Mapping

__all__ = [
    "DEFAULT_ENV_FILE",
    "DEFAULT_INTERNAL_IP",
    "DEFAULT_WIRED_IFACE",
    "detect_interface_ipv4",
    "is_wireless_interface",
    "main",
    "parse_env_file",
    "render_robot_shm_profile",
    "resolve_robot_network",
    "validate_ipv4",
    "write_network_env",
    "write_text_atomic",
]

DEFAULT_ENV_FILE = Path.home() / ".config" / "hc_robot" / "network.env"
DEFAULT_OUTPUT_XML = Path.home() / "shm_profile.xml"
DEFAULT_WIRED_IFACE = "eno1"
DEFAULT_INTERNAL_IP = "192.168.0.5"

_INET_RE = re.compile(r"\binet\s+(\d+\.\d+\.\d+\.\d+)/\d+")


def validate_ipv4(value: str, label: str = "IPv4 address") -> str:
    """Validate and normalize an IPv4 address string."""
    cleaned = value.strip()
    try:
        return str(ipaddress.IPv4Address(cleaned))
    except ipaddress.AddressValueError as exc:
        raise ValueError(f"{label} must be a valid IPv4 address: {value!r}") from exc


def parse_env_file(path: Path) -> dict[str, str]:
    """Parse simple ``KEY=VALUE`` pairs from an env file."""
    if not path.is_file():
        return {}
    result: dict[str, str] = {}
    for raw_line in path.read_text(encoding="utf-8").splitlines():
        line = raw_line.strip()
        if not line or line.startswith("#"):
            continue
        if line.startswith("export "):
            line = line[len("export ") :].strip()
        if "=" not in line:
            continue
        key, value = line.split("=", 1)
        key = key.strip()
        value = value.strip()
        if len(value) >= 2 and value[0] == value[-1] and value[0] in {"'", '"'}:
            value = value[1:-1]
        if key:
            result[key] = value
    return result


def is_wireless_interface(
    iface: str,
    sys_class_net: Path = Path("/sys/class/net"),
) -> bool:
    """Return True when ``iface`` is a wireless device."""
    iface_dir = sys_class_net / iface
    return (iface_dir / "wireless").exists() or (iface_dir / "phy80211").exists()


def detect_interface_ipv4(
    iface: str,
    *,
    allow_wifi: bool = False,
    addr_output: str | None = None,
    sys_class_net: Path = Path("/sys/class/net"),
) -> str:
    """Detect the primary global IPv4 address assigned to ``iface``."""
    cleaned_iface = iface.strip()
    if not cleaned_iface:
        raise ValueError("Wired interface name must not be empty")
    if not allow_wifi and is_wireless_interface(
        cleaned_iface, sys_class_net=sys_class_net
    ):
        raise RuntimeError(
            f"Refusing to bind robot DDS to wireless interface {cleaned_iface}"
        )
    if addr_output is None:
        proc = subprocess.run(
            ["ip", "-4", "-o", "addr", "show", "dev", cleaned_iface, "scope", "global"],
            capture_output=True,
            text=True,
            check=False,
        )
        if proc.returncode != 0:
            detail = proc.stderr.strip() or proc.stdout.strip() or "interface error"
            raise RuntimeError(f"Failed to query IPv4 on {cleaned_iface}: {detail}")
        addr_output = proc.stdout

    match = _INET_RE.search(addr_output)
    if not match:
        raise RuntimeError(
            f"No global IPv4 address found on interface {cleaned_iface}"
        )
    return validate_ipv4(match.group(1), label=f"IPv4 on {cleaned_iface}")


def resolve_robot_network(
    *,
    cli_wired_ip: str | None = None,
    cli_iface: str | None = None,
    cli_internal_ip: str | None = None,
    env: Mapping[str, str] | None = None,
    env_file: Path | None = None,
    allow_wifi: bool = False,
    addr_output: str | None = None,
    sys_class_net: Path = Path("/sys/class/net"),
) -> dict[str, str]:
    """Resolve ``wired_iface``, ``wired_ip``, ``internal_ip``, and ``wired_mode``."""
    environ = os.environ if env is None else env
    cfg_path = (
        Path(environ["HC_ROBOT_NETWORK_ENV"]).expanduser()
        if env_file is None and environ.get("HC_ROBOT_NETWORK_ENV")
        else (DEFAULT_ENV_FILE if env_file is None else env_file)
    )
    file_values = parse_env_file(cfg_path)

    wired_iface = (
        (cli_iface or "").strip()
        or environ.get("HC_ROBOT_WIRED_IFACE", "").strip()
        or file_values.get("HC_ROBOT_WIRED_IFACE", "").strip()
        or DEFAULT_WIRED_IFACE
    )
    internal_raw = (
        (cli_internal_ip or "").strip()
        or environ.get("HC_ROBOT_INTERNAL_IP", "").strip()
        or file_values.get("HC_ROBOT_INTERNAL_IP", "").strip()
        or DEFAULT_INTERNAL_IP
    )
    internal_ip = validate_ipv4(internal_raw, label="HC_ROBOT_INTERNAL_IP")

    wired_raw = ""
    for candidate in (
        cli_wired_ip,
        environ.get("HC_ROBOT_WIRED_IP"),
        file_values.get("HC_ROBOT_WIRED_IP"),
    ):
        if candidate is not None and candidate.strip():
            wired_raw = candidate.strip()
            break

    if not wired_raw or wired_raw.lower() == "auto":
        wired_ip = detect_interface_ipv4(
            wired_iface,
            allow_wifi=allow_wifi,
            addr_output=addr_output,
            sys_class_net=sys_class_net,
        )
        mode = "auto"
    else:
        wired_ip = validate_ipv4(wired_raw, label="HC_ROBOT_WIRED_IP")
        mode = "static"

    return {
        "wired_iface": wired_iface,
        "wired_ip": wired_ip,
        "internal_ip": internal_ip,
        "wired_mode": mode,
    }


def render_robot_shm_profile(internal_ip: str, wired_ip: str) -> str:
    """Render the robot's unified SHM + 16 MB UDPv4 FastDDS profile XML."""
    valid_internal = validate_ipv4(internal_ip, label="internal IP")
    valid_wired = validate_ipv4(wired_ip, label="wired IP")
    addresses = [
        f"                <address>{valid_internal}</address>  <!-- 机器人内部有线接口 -->"
    ]
    if valid_wired != valid_internal:
        addresses.append(
            f"                <address>{valid_wired}</address> <!-- HoloBrain 推理专用有线接口 -->"
        )
    addr_block = "\n".join(addresses)
    return (
        '<?xml version="1.0" encoding="UTF-8"?>\n'
        '<profiles xmlns="http://www.eprosima.com/XMLSchemas/fastRTPS_Profiles">\n'
        "    <transport_descriptors>\n"
        "        <transport_descriptor>\n"
        "            <transport_id>shm_transport</transport_id>\n"
        "            <type>SHM</type>\n"
        "            <segment_size>134217728</segment_size>\n"
        "        </transport_descriptor>\n"
        "\n"
        "        <transport_descriptor>\n"
        "            <transport_id>udp_transport</transport_id>\n"
        "            <type>UDPv4</type>\n"
        "            <sendBufferSize>16777216</sendBufferSize>\n"
        "            <receiveBufferSize>16777216</receiveBufferSize>\n"
        "            <interfaceWhiteList>\n"
        f"{addr_block}\n"
        "            </interfaceWhiteList>\n"
        "        </transport_descriptor>\n"
        "    </transport_descriptors>\n"
        "\n"
        '    <participant profile_name="default_participant" is_default_profile="true">\n'
        "        <rtps>\n"
        "            <userTransports>\n"
        "                <transport_id>shm_transport</transport_id>\n"
        "                <transport_id>udp_transport</transport_id>\n"
        "            </userTransports>\n"
        "            <useBuiltinTransports>false</useBuiltinTransports>\n"
        "        </rtps>\n"
        "    </participant>\n"
        "</profiles>\n"
    )


def write_text_atomic(path: Path, content: str) -> bool:
    """Write ``content`` to ``path`` atomically; return True when changed."""
    path.parent.mkdir(parents=True, exist_ok=True)
    if path.is_file() and path.read_text(encoding="utf-8") == content:
        return False
    fd, tmp_name = tempfile.mkstemp(prefix=f".{path.name}.", dir=str(path.parent))
    tmp_path = Path(tmp_name)
    try:
        with os.fdopen(fd, "w", encoding="utf-8") as handle:
            handle.write(content)
        if path.exists():
            os.chmod(tmp_path, path.stat().st_mode & 0o777)
        else:
            os.chmod(tmp_path, 0o644)
        os.replace(tmp_path, path)
    except BaseException:
        tmp_path.unlink(missing_ok=True)
        raise
    return True


def write_network_env(
    wired_ip_or_auto: str,
    *,
    wired_iface: str = DEFAULT_WIRED_IFACE,
    internal_ip: str = DEFAULT_INTERNAL_IP,
    env_file: Path = DEFAULT_ENV_FILE,
) -> bool:
    """Write ``~/.config/hc_robot/network.env``."""
    valid_internal = validate_ipv4(internal_ip, label="internal IP")
    cleaned_iface = wired_iface.strip() or DEFAULT_WIRED_IFACE
    cleaned_wired = wired_ip_or_auto.strip()
    if cleaned_wired.lower() == "auto" or not cleaned_wired:
        wired_line = "HC_ROBOT_WIRED_IP=auto"
    else:
        wired_line = f"HC_ROBOT_WIRED_IP={validate_ipv4(cleaned_wired, label='wired IP')}"
    lines = [
        "# Single source of truth for HC_X1 / HC-teleop-robotic wired DDS IP.",
        "# Update with: ~/HC_X1/scripts/set_robot_network.sh <IP | auto>",
        f"HC_ROBOT_WIRED_IFACE={cleaned_iface}",
        wired_line,
        f"HC_ROBOT_INTERNAL_IP={valid_internal}",
    ]
    return write_text_atomic(env_file, "\n".join(lines) + "\n")


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    subparsers = parser.add_subparsers(dest="command", required=True)

    p_ensure = subparsers.add_parser(
        "ensure", help="Resolve robot wired IP and keep shm_profile.xml up to date"
    )
    p_ensure.add_argument("--output", type=Path, default=DEFAULT_OUTPUT_XML)
    p_ensure.add_argument("--ip", default=None)
    p_ensure.add_argument("--iface", default=None)
    p_ensure.add_argument("--internal-ip", default=None)
    p_ensure.add_argument("--env-file", type=Path, default=None)
    p_ensure.add_argument("--allow-wifi", action="store_true")
    p_ensure.add_argument("--shell", action="store_true")

    p_write = subparsers.add_parser("write-env", help="Write robot network.env")
    p_write.add_argument("--ip", required=True)
    p_write.add_argument("--iface", default=DEFAULT_WIRED_IFACE)
    p_write.add_argument("--internal-ip", default=DEFAULT_INTERNAL_IP)
    p_write.add_argument("--env-file", type=Path, default=DEFAULT_ENV_FILE)

    args = parser.parse_args(argv)
    try:
        if args.command == "write-env":
            write_network_env(
                args.ip,
                wired_iface=args.iface,
                internal_ip=args.internal_ip,
                env_file=args.env_file,
            )
            return 0

        if args.command == "ensure":
            resolved = resolve_robot_network(
                cli_wired_ip=args.ip,
                cli_iface=args.iface,
                cli_internal_ip=args.internal_ip,
                env_file=args.env_file,
                allow_wifi=args.allow_wifi,
            )
            xml = render_robot_shm_profile(
                internal_ip=resolved["internal_ip"],
                wired_ip=resolved["wired_ip"],
            )
            out_path = args.output.expanduser()
            write_text_atomic(out_path, xml)
            if args.shell:
                for k, v in (
                    ("HC_ROBOT_WIRED_IFACE", resolved["wired_iface"]),
                    ("HC_ROBOT_WIRED_IP", resolved["wired_ip"]),
                    ("HC_ROBOT_INTERNAL_IP", resolved["internal_ip"]),
                    ("HC_ROBOT_WIRED_MODE", resolved["wired_mode"]),
                    ("HC_ROBOT_DDS_PROFILE", str(out_path)),
                ):
                    print(f"{k}={shlex.quote(v)}")
            else:
                print(
                    f"[robot-dds] wired={resolved['wired_ip']} ({resolved['wired_iface']}/{resolved['wired_mode']}) "
                    f"internal={resolved['internal_ip']} profile={out_path}"
                )
            return 0
    except (ValueError, RuntimeError, OSError) as exc:
        print(f"[robot-dds] ERROR: {exc}", file=sys.stderr)
        return 2

    return 2


if __name__ == "__main__":
    raise SystemExit(main())

