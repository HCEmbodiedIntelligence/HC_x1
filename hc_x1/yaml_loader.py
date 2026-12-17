"""Recursive base_config YAML loader for HC_X1 hardware & smoother configs."""

from __future__ import annotations

import copy
from pathlib import Path
from typing import Any

import yaml


def deep_merge_yaml_maps(base: dict[str, Any], override: dict[str, Any]) -> dict[str, Any]:
    """Recursively merge *override* onto *base*; keys set to None delete base keys."""
    result = copy.deepcopy(base)
    for key, val in override.items():
        if key == "base_config":
            continue
        if val is None:
            result.pop(key, None)
        elif isinstance(val, dict) and isinstance(result.get(key), dict):
            result[key] = deep_merge_yaml_maps(result[key], val)
        else:
            result[key] = copy.deepcopy(val)
    return result


def load_yaml_with_base(path: str | Path, *, _depth: int = 0) -> dict[str, Any]:
    """Load a YAML mapping, recursively resolving optional relative `base_config`."""
    if _depth > 8:
        raise ValueError(f"YAML base_config inheritance depth exceeded at {path}")
    file_path = Path(path).expanduser().resolve()
    raw = yaml.safe_load(file_path.read_text(encoding="utf-8"))
    if raw is None:
        return {}
    if not isinstance(raw, dict):
        raise ValueError(f"Expected YAML mapping in {file_path}")
    base_ref = raw.get("base_config")
    if not base_ref:
        return raw
    base_path = Path(str(base_ref))
    if not base_path.is_absolute():
        base_path = (file_path.parent / base_path).resolve()
    base_dict = load_yaml_with_base(base_path, _depth=_depth + 1)
    return deep_merge_yaml_maps(base_dict, raw)
