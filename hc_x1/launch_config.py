"""Resolve the driver and optional Python smoother configs before opening hardware."""

from pathlib import Path
import sys
from tempfile import NamedTemporaryFile

import yaml

from hc_x1.yaml_loader import load_yaml_with_base


def resolve_smoothing(
    hardware_path: Path, session_dir: Path, force_python: bool = False
) -> tuple[Path, Path | None]:
    """Return the effective driver YAML and, only for Python, its matching config."""
    hardware_path = hardware_path.expanduser().resolve()
    hardware = load_yaml_with_base(hardware_path)
    smoothing = hardware.get("command_smoothing", {})
    if not isinstance(smoothing, dict) or not isinstance(smoothing.get("enabled", True), bool):
        raise ValueError(f"{hardware_path}: command_smoothing.enabled must be a boolean")
    cpp_enabled = smoothing.get("enabled", True)
    if cpp_enabled and not force_python:
        return hardware_path, None

    # X1 has a single three-axis waist. X1L uses two channels and four axes.
    robot = hardware.get("robot_name")
    filenames = {"hc_tj": "x1_hardware.yaml", "hc_tj_x1l": "x1l_hardware.yaml"}
    if robot not in filenames:
        raise ValueError(f"{hardware_path}: unknown robot_name for Python smoothing: {robot!r}")
    python_path = Path(__file__).resolve().parents[1] / "config" / filenames[robot]
    python = load_yaml_with_base(python_path)["control"]["command_smoothing"]
    waist = hardware.get("waist", {})
    joints = list(waist.get("joints", []))
    for channel in waist.get("channels", []):
        joints.extend(channel["joints"])
    if joints != python["joint_groups"]["waist"]:
        raise ValueError(f"{hardware_path}: waist joints do not match {python_path}")
    if python["output_topic"] != "/control/joint_cmd":
        raise ValueError(f"{python_path}: output_topic must match the unsmoothed driver input")

    if cpp_enabled:
        # The driver chooses /control/joint_cmd only when its internal filter is off.
        # Inherit all other parameters, including read-only and homing settings.
        override = {"base_config": str(hardware_path), "command_smoothing": {"enabled": False}}
        with NamedTemporaryFile(
            mode="w", encoding="utf-8", dir=session_dir,
            prefix="hardware_python_", suffix=".yaml", delete=False,
        ) as output:
            yaml.safe_dump(override, output)
            hardware_path = Path(output.name)
    return hardware_path, python_path


if __name__ == "__main__":
    source, session, force = sys.argv[1:]
    try:
        if force not in {"0", "1"}:
            raise ValueError("HC_X1_FORCE_PYTHON_SMOOTHER must be 0 or 1")
        driver, smoother = resolve_smoothing(Path(source), Path(session), force == "1")
        for path in (driver, smoother):
            if path is not None:
                if "\n" in str(path):
                    raise ValueError("configuration paths cannot contain newlines")
                print(path)
    except (KeyError, OSError, ValueError, yaml.YAMLError) as exc:
        sys.exit(f"[HC_X1L] 关节平滑配置错误: {exc}")
