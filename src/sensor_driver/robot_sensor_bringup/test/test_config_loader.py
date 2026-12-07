"""Tests for robot_sensor_bringup.config_loader."""

from pathlib import Path
import shutil
import sys

import pytest
import yaml

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from robot_sensor_bringup import config_loader

CONFIG = Path(__file__).resolve().parents[1] / "config"


def _copy_config(tmp_path: Path) -> Path:
    dest = tmp_path / "config"
    shutil.copytree(CONFIG, dest)
    return dest


def _rewrite(path: Path, mutate) -> None:
    data = yaml.safe_load(path.read_text(encoding="utf-8"))
    mutate(data)
    path.write_text(yaml.safe_dump(data, sort_keys=False), encoding="utf-8")


def test_default_config_loads():
    sensors = config_loader.load_sensors(str(CONFIG))
    assert [sensor["role"] for sensor in sensors] == ["camera", "ld06"]

    cameras = config_loader.enabled_cameras(str(CONFIG))
    lidars = config_loader.enabled_lidars(str(CONFIG))
    assert [sensor["role"] for sensor in cameras] == ["camera"]
    assert [sensor["role"] for sensor in lidars] == ["ld06"]

    args = config_loader.orbbec_launch_args(cameras[0])
    assert args["camera_name"] == "camera"
    assert args["enable_laser"] == "true"
    assert args["color_width"] == "640"
    assert args["color_height"] == "480"
    assert args["publish_tf"] == "true"
    assert "serial_number" not in args
    assert "usb_port" not in args
    assert "enable_imu_merger" not in args
    assert "imu_topic" not in args
    assert config_loader.imu_merger_enabled(cameras[0]) is True
    assert config_loader.imu_merger_topic(cameras[0]) == "/camera/imu"
    assert config_loader.orbbec_launch_path(cameras[0]) == "gemini_330_series.launch.py"

    assert config_loader.load_static_transforms(str(CONFIG)) == []


def test_enabled_must_be_bool(tmp_path):
    config = _copy_config(tmp_path)
    path = config / "lidars" / "ld06.yaml"
    _rewrite(path, lambda data: data.update(enabled="yes"))
    with pytest.raises(ValueError, match="ld06.yaml"):
        config_loader.load_sensors(str(config))


def test_enabled_sensor_rejects_fill_me(tmp_path):
    config = _copy_config(tmp_path)
    path = config / "lidars" / "ld06.yaml"
    _rewrite(path, lambda data: data["extrinsic"].update(x="<FILL_ME>"))
    with pytest.raises(ValueError, match="ld06.yaml"):
        config_loader.load_sensors(str(config))


def test_disabled_sensor_is_omitted_from_drivers_and_tf(tmp_path):
    config = _copy_config(tmp_path)
    path = config / "lidars" / "ld06.yaml"
    camera = config / "cameras" / "orbbec" / "camera.yaml"
    _rewrite(camera, lambda data: data["extrinsic"].update(publish_tf=True))
    _rewrite(path, lambda data: data.update(enabled=False))

    sensors = config_loader.load_sensors(str(config))
    assert [sensor["role"] for sensor in sensors] == ["camera", "ld06"]
    assert config_loader.enabled_lidars(str(config)) == []
    names = [item["name"] for item in config_loader.load_static_transforms(str(config))]
    assert "base_link_to_base_laser" not in names
    assert "base_link_to_camera" in names


def test_frame_mismatch_raises(tmp_path):
    config = _copy_config(tmp_path)
    path = config / "lidars" / "ld06.yaml"
    _rewrite(path, lambda data: data["extrinsic"].update(child_frame="wrong_frame"))
    with pytest.raises(ValueError, match="ld06.yaml"):
        config_loader.load_sensors(str(config))


def test_duplicate_transform_name_raises(tmp_path):
    config = _copy_config(tmp_path)
    lidar = config / "lidars" / "ld06.yaml"
    camera = config / "cameras" / "orbbec" / "camera.yaml"
    _rewrite(lidar, lambda data: data["extrinsic"].update(
        name="base_link_to_camera", publish_tf=True))
    _rewrite(camera, lambda data: data["extrinsic"].update(publish_tf=True))
    with pytest.raises(ValueError, match="duplicate static transform name"):
        config_loader.load_static_transforms(str(config))


def test_missing_extrinsic_name_uses_frames(tmp_path):
    config = _copy_config(tmp_path)
    path = config / "lidars" / "ld06.yaml"

    def drop_name(data):
        data["extrinsic"].pop("name")
        data["extrinsic"]["publish_tf"] = True

    _rewrite(path, drop_name)
    names = [item["name"] for item in config_loader.load_static_transforms(str(config))]
    assert "base_link_to_base_laser" in names


def test_camera_info_missing_fx_raises(tmp_path):
    config = _copy_config(tmp_path)
    path = config / "cameras" / "orbbec" / "camera.yaml"

    def fill_info(data):
        data["camera_info"] = {
            "width": 640,
            "height": 480,
            "fy": 1.0,
            "cx": 1.0,
            "cy": 1.0,
            "distortion_model": "plumb_bob",
            "distortion_coefficients": [0.0],
        }

    _rewrite(path, fill_info)
    with pytest.raises(ValueError, match="camera.yaml"):
        config_loader.load_sensors(str(config))


def test_camera_tf_is_not_published(tmp_path):
    config = _copy_config(tmp_path)
    path = config / "cameras" / "orbbec" / "camera.yaml"

    def add_internal(data):
        data["extrinsic"]["publish_tf"] = True
        data["camera_tf"] = [{
            "name": "camera_link_to_camera_depth_frame",
            "parent_frame": "camera_link",
            "child_frame": "camera_depth_frame",
            "x": 0.0, "y": 0.0, "z": 0.0,
            "roll": 0.0, "pitch": 0.0, "yaw": 0.0,
        }]

    _rewrite(path, add_internal)
    names = [item["name"] for item in config_loader.load_static_transforms(str(config))]
    assert "camera_link_to_camera_depth_frame" not in names
    assert "base_link_to_camera" in names


def test_disabled_camera_omits_its_transforms(tmp_path):
    config = _copy_config(tmp_path)
    path = config / "cameras" / "orbbec" / "camera.yaml"
    _rewrite(path, lambda data: data.update(enabled=False))
    names = [item["name"] for item in config_loader.load_static_transforms(str(config))]
    assert "base_link_to_camera" not in names


def test_imu_merger_switch(tmp_path):
    config = _copy_config(tmp_path)
    path = config / "cameras" / "orbbec" / "camera.yaml"
    camera = config_loader.enabled_cameras(str(config))[0]
    assert config_loader.imu_merger_enabled(camera) is True

    _rewrite(path, lambda data: data.update(enable_imu_merger=False))
    camera = config_loader.enabled_cameras(str(config))[0]
    assert config_loader.imu_merger_enabled(camera) is False

    _rewrite(path, lambda data: data["driver"]["params"].update(enable_accel=False))
    _rewrite(path, lambda data: data.update(enable_imu_merger=True))
    camera = config_loader.enabled_cameras(str(config))[0]
    assert config_loader.imu_merger_enabled(camera) is False

    _rewrite(path, lambda data: data.update(enable_imu_merger="yes"))
    with pytest.raises(ValueError, match="enable_imu_merger"):
        config_loader.load_sensors(str(config))

    _rewrite(path, lambda data: data.update(enable_imu_merger=True, imu_topic="/imu/data_raw"))
    camera = config_loader.enabled_cameras(str(config))[0]
    assert config_loader.imu_merger_topic(camera) == "/imu/data_raw"

    _rewrite(path, lambda data: data.update(imu_topic="imu"))
    with pytest.raises(ValueError, match="imu_topic"):
        config_loader.load_sensors(str(config))


def test_unsupported_orbbec_model(tmp_path):
    config = _copy_config(tmp_path)
    path = config / "cameras" / "orbbec" / "camera.yaml"
    _rewrite(path, lambda data: data["driver"].update(model="gemini_305_series"))
    camera = config_loader.enabled_cameras(str(config))[0]
    with pytest.raises(ValueError, match="camera.yaml"):
        config_loader.orbbec_launch_path(camera)
