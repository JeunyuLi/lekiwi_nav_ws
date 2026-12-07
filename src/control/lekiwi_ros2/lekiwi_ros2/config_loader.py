"""Load and validate the LeKiwi base config."""

from __future__ import annotations

from pathlib import Path
from typing import Any

import yaml

FILL_ME = "<FILL_ME>"
PARAMETER_KEYS = (
    "port_name",
    "left_wheel_id",
    "back_wheel_id",
    "right_wheel_id",
    "wheel_radius",
    "base_radius",
    "max_wheel_raw",
    "max_linear_mps",
    "max_angular_radps",
    "rate_hz",
    "cmd_timeout_s",
    "cmd_vel_topic",
    "joint_states_topic",
    "odom_topic",
    "odom_frame",
    "base_frame",
    "publish_tf",
)
WHEEL_ID_KEYS = ("left_wheel_id", "back_wheel_id", "right_wheel_id")


def default_config_dir() -> str:
    from ament_index_python.packages import get_package_share_directory

    return str(Path(get_package_share_directory("lekiwi_ros2")) / "config")


def load_base(config_dir: str) -> dict:
    """Read and validate ``<config_dir>/base/lekiwi.yaml``."""
    path = Path(config_dir) / "base" / "lekiwi.yaml"
    if not path.is_file():
        raise ValueError(f"{path}: base config not found")
    data = _read_mapping(path)
    actual = data.get("type")
    if actual != "lekiwi":
        raise ValueError(f"{path}: type must be 'lekiwi', got {actual!r}")
    enabled = data.get("enabled", None)
    if not isinstance(enabled, bool):
        raise ValueError(f"{path}: enabled must be a bool, got {enabled!r}")
    if enabled:
        _reject_fill_me(data, path)
        params = (data.get("driver") or {}).get("parameters") or {}
        if not isinstance(params, dict):
            raise ValueError(f"{path}: driver.parameters must be a mapping")
        missing = [key for key in PARAMETER_KEYS if key not in params]
        if missing:
            raise ValueError(f"{path}: driver.parameters missing {missing}")
        ids = [params[key] for key in WHEEL_ID_KEYS]
        if len(set(ids)) != len(ids):
            raise ValueError(
                f"{path}: left_wheel_id, back_wheel_id and right_wheel_id must be unique, got {ids}"
            )
    data["_path"] = str(path)
    return data


def node_parameters(base: dict) -> dict:
    """Return a copy of ``driver.parameters``."""
    params = (base.get("driver") or {}).get("parameters") or {}
    return dict(params)


def _read_mapping(path: Path) -> dict:
    try:
        raw = yaml.safe_load(path.read_text(encoding="utf-8"))
    except yaml.YAMLError as exc:
        raise ValueError(f"{path}: invalid yaml: {exc}") from exc
    if not isinstance(raw, dict):
        raise ValueError(f"{path}: yaml root must be a mapping")
    return raw


def _reject_fill_me(value: Any, path: Path | str, where: str = "") -> None:
    if isinstance(value, str) and value == FILL_ME:
        location = f" {where}" if where else ""
        raise ValueError(f"{path}:{location} contains {FILL_ME}")
    if isinstance(value, dict):
        for key, item in value.items():
            child = f"{where}.{key}" if where else str(key)
            _reject_fill_me(item, path, child)
    elif isinstance(value, list):
        for index, item in enumerate(value):
            _reject_fill_me(item, path, f"{where}[{index}]")
