"""Tests for lekiwi_ros2.config_loader."""

from pathlib import Path
import shutil
import sys

import pytest
import yaml

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from lekiwi_ros2 import config_loader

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
    base = config_loader.load_base(str(CONFIG))
    assert base["role"] == "lekiwi_base"
    assert base["type"] == "lekiwi"
    assert base["enabled"] is True
    assert base["_path"].endswith("base/lekiwi.yaml")

    params = config_loader.node_parameters(base)
    assert params["port_name"] == "/dev/ttyACM0"
    assert params["left_wheel_id"] == 7
    assert params["back_wheel_id"] == 8
    assert params["right_wheel_id"] == 9
    assert params["odom_topic"] == "odom_raw"
    assert params["base_frame"] == "base_footprint"
    assert params["publish_tf"] is False
    assert set(config_loader.PARAMETER_KEYS) <= set(params)
    params["port_name"] = "/dev/ttyACM9"
    assert config_loader.node_parameters(base)["port_name"] == "/dev/ttyACM0"


def test_type_must_be_lekiwi(tmp_path):
    config = _copy_config(tmp_path)
    path = config / "base" / "lekiwi.yaml"
    _rewrite(path, lambda data: data.update(type="lidar"))
    with pytest.raises(ValueError, match="lekiwi.yaml"):
        config_loader.load_base(str(config))


def test_enabled_must_be_bool(tmp_path):
    config = _copy_config(tmp_path)
    path = config / "base" / "lekiwi.yaml"
    _rewrite(path, lambda data: data.update(enabled="yes"))
    with pytest.raises(ValueError, match="lekiwi.yaml"):
        config_loader.load_base(str(config))


def test_enabled_config_rejects_fill_me(tmp_path):
    config = _copy_config(tmp_path)
    path = config / "base" / "lekiwi.yaml"
    _rewrite(path, lambda data: data["driver"]["parameters"].update(port_name="<FILL_ME>"))
    with pytest.raises(ValueError, match="lekiwi.yaml"):
        config_loader.load_base(str(config))


def test_missing_parameter_key(tmp_path):
    config = _copy_config(tmp_path)
    path = config / "base" / "lekiwi.yaml"

    def drop_port(data):
        del data["driver"]["parameters"]["port_name"]

    _rewrite(path, drop_port)
    with pytest.raises(ValueError, match="port_name"):
        config_loader.load_base(str(config))


def test_duplicate_wheel_ids(tmp_path):
    config = _copy_config(tmp_path)
    path = config / "base" / "lekiwi.yaml"
    _rewrite(
        path,
        lambda data: data["driver"]["parameters"].update(
            left_wheel_id=7, back_wheel_id=7, right_wheel_id=9
        ),
    )
    with pytest.raises(ValueError, match="unique"):
        config_loader.load_base(str(config))


def test_disabled_config_allows_fill_me(tmp_path):
    config = _copy_config(tmp_path)
    path = config / "base" / "lekiwi.yaml"
    def disable(data):
        data["enabled"] = False
        data["driver"]["parameters"]["port_name"] = "<FILL_ME>"

    _rewrite(path, disable)
    base = config_loader.load_base(str(config))
    assert base["enabled"] is False
