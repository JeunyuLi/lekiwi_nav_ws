"""Load and validate the single robot_sensor_bringup config tree."""

from __future__ import annotations

from pathlib import Path
from typing import Any

import yaml

FILL_ME = "<FILL_ME>"
POSE_KEYS = ("x", "y", "z", "roll", "pitch", "yaw")
TRANSFORM_KEYS = ("name", "parent_frame", "child_frame", *POSE_KEYS)
CAMERA_INFO_NUMBER_KEYS = ("width", "height", "fx", "fy", "cx", "cy")
CAMERA_INFO_KEYS = (*CAMERA_INFO_NUMBER_KEYS, "distortion_model", "distortion_coefficients")
ORBBEC_LAUNCH_FILES = {
    "gemini_330_series": "gemini_330_series.launch.py",
}
_OPTIONAL_ORBBEC_ARGS = ("serial_number", "usb_port")


def default_config_dir() -> str:
    """Prefer the source tree so YAML edits apply on the next launch.

    ``install/.../share/robot_sensor_bringup`` is four levels below the
    workspace root. When ``src/sensor_driver/robot_sensor_bringup/config``
    exists, use it. A deployed install without that tree keeps the copy
    made at build time.
    """
    from ament_index_python.packages import get_package_share_directory

    installed = Path(get_package_share_directory("robot_sensor_bringup")) / "config"
    workspace = installed.parent.parents[3]
    source = workspace / "src" / "sensor_driver" / "robot_sensor_bringup" / "config"
    if source.is_dir():
        return str(source)
    return str(installed)


def load_sensors(config_dir: str) -> list[dict]:
    """Return every camera and lidar entry, including disabled ones.

    Cameras under ``cameras/orbbec`` come first, then lidars. Each group is
    sorted by file name.
    """
    root = Path(config_dir)
    sensors: list[dict] = []
    sensors.extend(_load_sensor_dir(root / "cameras" / "orbbec", "orbbec"))
    sensors.extend(_load_sensor_dir(root / "lidars", "lidar"))
    return sensors


def enabled_cameras(config_dir: str) -> list[dict]:
    return [sensor for sensor in load_sensors(config_dir) if sensor["type"] == "orbbec" and sensor["enabled"]]


def enabled_lidars(config_dir: str) -> list[dict]:
    return [sensor for sensor in load_sensors(config_dir) if sensor["type"] == "lidar" and sensor["enabled"]]


def orbbec_launch_args(sensor: dict) -> dict[str, str]:
    """Stringify ``driver.params`` for ``gemini_330_series.launch.py``."""
    params = dict(((sensor.get("driver") or {}).get("params") or {}))
    camera_name = params.pop("camera_name", None)
    if camera_name is None or camera_name == "":
        camera_name = sensor.get("role")
    args = {"camera_name": _stringify(camera_name)}
    for key, value in params.items():
        if key in _OPTIONAL_ORBBEC_ARGS and (value is None or value == ""):
            continue
        args[key] = _stringify(value)
    return args


def imu_merger_enabled(sensor: dict) -> bool:
    """Whether to publish one sensor_msgs/Imu from the camera gyro and accel topics.

    ``enable_imu_merger`` stays outside ``driver.params`` so it is not forwarded
    to the Orbbec launch file. The driver's own synced IMU replaces the split
    topics, so the merger stays off in that mode.
    """
    if sensor.get("enable_imu_merger") is not True:
        return False
    params = (sensor.get("driver") or {}).get("params") or {}
    if params.get("enable_sync_output_accel_gyro"):
        return False
    return bool(params.get("enable_accel") and params.get("enable_gyro"))


def imu_merger_topic(sensor: dict) -> str:
    """Absolute output topic for ``camera_imu_merger``.

    ``imu_topic`` in the camera YAML overrides the default
    ``/<camera_name>/imu``.
    """
    topic = sensor.get("imu_topic")
    if isinstance(topic, str) and topic.startswith("/"):
        return topic
    params = (sensor.get("driver") or {}).get("params") or {}
    camera_name = params.get("camera_name") or sensor.get("role") or "camera"
    return f"/{camera_name}/imu"


def orbbec_launch_path(sensor: dict) -> str:
    model = (sensor.get("driver") or {}).get("model")
    launch_file = ORBBEC_LAUNCH_FILES.get(model)
    if launch_file is None:
        raise ValueError(
            f"{_source(sensor)}: unsupported orbbec model {model!r}; "
            "expected 'gemini_330_series'"
        )
    return launch_file


def load_static_transforms(config_dir: str) -> list[dict]:
    """Chassis transforms first, then extrinsics of enabled sensors."""
    root = Path(config_dir)
    transforms: list[dict] = []
    transforms.extend(_load_other_static_tf(root / "static_tf" / "other_static_tf.yaml"))
    for sensor in load_sensors(config_dir):
        if not sensor["enabled"]:
            continue
        extrinsic = sensor.get("extrinsic") or {}
        if extrinsic.get("publish_tf") is True:
            item = dict(extrinsic)
            if not item.get("name"):
                parent = item.get("parent_frame")
                child = item.get("child_frame")
                item["name"] = f"{parent}_to_{child}"
            transforms.append(_normalize_transform(item, _source(sensor)))
    _assert_unique_transforms(transforms)
    return [_public_transform(item) for item in transforms]


def _load_sensor_dir(directory: Path, expected_type: str) -> list[dict]:
    if not directory.is_dir():
        return []
    sensors = []
    for path in sorted(directory.glob("*.yaml")):
        data = _read_mapping(path)
        _validate_sensor(data, path, expected_type)
        data["_path"] = str(path)
        sensors.append(data)
    return sensors


def _validate_sensor(data: dict, path: Path, expected_type: str) -> None:
    actual = data.get("type")
    if actual != expected_type:
        raise ValueError(f"{path}: type must be {expected_type!r}, got {actual!r}")
    enabled = data.get("enabled", None)
    if not isinstance(enabled, bool):
        raise ValueError(f"{path}: enabled must be a bool, got {enabled!r}")
    if not enabled:
        return
    _reject_fill_me(data, path)
    _validate_frame(data, path)
    _validate_camera_info(data, path)
    _validate_imu_merger(data, path)


def _validate_imu_merger(data: dict, path: Path) -> None:
    if data.get("type") != "orbbec":
        return
    if "enable_imu_merger" in data and not isinstance(data["enable_imu_merger"], bool):
        raise ValueError(
            f"{path}: enable_imu_merger must be a bool, got {data['enable_imu_merger']!r}"
        )
    if "imu_topic" not in data:
        return
    topic = data["imu_topic"]
    if not isinstance(topic, str) or not topic.startswith("/"):
        raise ValueError(f"{path}: imu_topic must be an absolute topic, got {topic!r}")


def _validate_frame(data: dict, path: Path) -> None:
    child = (data.get("extrinsic") or {}).get("child_frame")
    if data["type"] == "orbbec":
        params = (data.get("driver") or {}).get("params") or {}
        camera_name = params.get("camera_name") or data.get("role")
        expected = f"{camera_name}_link"
        if child != expected:
            raise ValueError(
                f"{path}: extrinsic.child_frame must be {expected!r}, got {child!r}"
            )
        return
    frame_id = ((data.get("driver") or {}).get("parameters") or {}).get("frame_id")
    if child != frame_id:
        raise ValueError(
            f"{path}: extrinsic.child_frame must equal driver.parameters.frame_id "
            f"({frame_id!r}), got {child!r}"
        )


def _is_number(value: Any) -> bool:
    return not isinstance(value, bool) and isinstance(value, (int, float))


def _validate_camera_info(data: dict, path: Path) -> None:
    info = data.get("camera_info", None)
    if info is None or info == {}:
        return
    if not isinstance(info, dict):
        raise ValueError(f"{path}: camera_info must be a mapping")
    missing = [key for key in CAMERA_INFO_KEYS if key not in info]
    if missing:
        raise ValueError(f"{path}: camera_info missing {missing}")
    for key in CAMERA_INFO_NUMBER_KEYS:
        if not _is_number(info[key]):
            raise ValueError(f"{path}: camera_info.{key} must be a number")
    model = info["distortion_model"]
    if not isinstance(model, str) or model == "":
        raise ValueError(f"{path}: camera_info.distortion_model must be a string")
    coefficients = info["distortion_coefficients"]
    if not isinstance(coefficients, list) or any(not _is_number(item) for item in coefficients):
        raise ValueError(f"{path}: camera_info.distortion_coefficients must be a list of numbers")


def _load_other_static_tf(path: Path) -> list[dict]:
    if not path.is_file():
        raise ValueError(f"{path}: static tf config not found")
    raw = _read_mapping(path)
    entries = raw.get("static_transforms", [])
    if entries is None:
        entries = []
    if not isinstance(entries, list):
        raise ValueError(f"{path}: static_transforms must be a list")
    transforms = []
    for index, item in enumerate(entries):
        if not isinstance(item, dict):
            raise ValueError(f"{path}: static_transforms[{index}] must be a mapping")
        enabled = item.get("enabled", True)
        if not isinstance(enabled, bool):
            raise ValueError(f"{path}: static transform {item.get('name')!r} enabled must be a bool")
        if not enabled:
            continue
        _reject_fill_me(item, path)
        transforms.append(_normalize_transform(item, path))
    return transforms


def _normalize_transform(item: dict, path: Path | str) -> dict:
    missing = [key for key in TRANSFORM_KEYS if key not in item or item[key] in (None, "")]
    if missing:
        raise ValueError(f"{path}: static transform missing {missing}")
    pose = {}
    for key in POSE_KEYS:
        value = item[key]
        if isinstance(value, bool) or not isinstance(value, (int, float)):
            raise ValueError(f"{path}: static transform {item.get('name')!r} {key} must be a number")
        pose[key] = value
    return {
        "name": str(item["name"]),
        "parent_frame": str(item["parent_frame"]),
        "child_frame": str(item["child_frame"]),
        "_path": str(path),
        **pose,
    }


def _assert_unique_transforms(transforms: list[dict]) -> None:
    names: dict[str, str] = {}
    children: dict[str, str] = {}
    for transform in transforms:
        name = transform["name"]
        child = transform["child_frame"]
        path = transform["_path"]
        if name in names:
            raise ValueError(
                f"{path}: duplicate static transform name {name!r} (also in {names[name]})"
            )
        if child in children:
            raise ValueError(
                f"{path}: duplicate static transform child_frame {child!r} "
                f"(also in {children[child]})"
            )
        names[name] = path
        children[child] = path


def _public_transform(transform: dict) -> dict:
    return {key: transform[key] for key in TRANSFORM_KEYS}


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


def _stringify(value: Any) -> str:
    if isinstance(value, bool):
        return "true" if value else "false"
    return str(value)


def _source(sensor: dict) -> str:
    return str(sensor.get("_path") or sensor.get("role") or "sensor")
