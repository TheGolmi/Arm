"""Tests for config loading and validation."""

from __future__ import annotations

import copy
from pathlib import Path
from typing import Any

import pytest

from robot_arm.config import DEFAULT_CONFIG_PATH, ConfigError, config_from_dict, load_config
from tests.conftest import TEST_CONFIG


def raw_config() -> dict[str, Any]:
    return copy.deepcopy(TEST_CONFIG)


def test_shipped_config_file_is_valid() -> None:
    cfg = load_config(DEFAULT_CONFIG_PATH)
    assert cfg.num_joints == 4
    assert cfg.joint_names == ("base", "shoulder", "elbow", "wrist")
    assert "home" in cfg.poses and cfg.poses["home"] == cfg.home_pose
    assert Path(cfg.vision.labels_path).is_file()


def test_shipped_labels_file_has_80_coco_classes() -> None:
    cfg = load_config(DEFAULT_CONFIG_PATH)
    labels = Path(cfg.vision.labels_path).read_text().split("\n")
    assert [label for label in labels if label][:2] == ["person", "bicycle"]
    assert len([label for label in labels if label]) == 80


def test_joint_index_by_name_and_number() -> None:
    cfg = config_from_dict(raw_config())
    assert cfg.joint_index("elbow") == 2
    assert cfg.joint_index("2") == 2
    assert cfg.joint_index(3) == 3
    with pytest.raises(KeyError):
        cfg.joint_index("knee")
    with pytest.raises(KeyError):
        cfg.joint_index(9)


def test_unknown_key_is_an_error() -> None:
    raw = raw_config()
    raw["motion"]["max_sped_dps"] = 10  # typo
    with pytest.raises(ConfigError, match="max_sped_dps"):
        config_from_dict(raw)


def test_every_problem_is_reported_at_once() -> None:
    raw = raw_config()
    raw["joints"][0]["min_deg"] = 180  # min > max
    raw["joints"][1]["home_deg"] = 5  # home outside limits
    with pytest.raises(ConfigError) as info:
        config_from_dict(raw)
    message = str(info.value)
    assert "joint 'base'" in message and "joint 'shoulder'" in message


def test_pose_with_wrong_length_or_out_of_limits() -> None:
    raw = raw_config()
    raw["poses"] = {"short": [90, 90], "wild": [90, 90, 90, 179]}
    with pytest.raises(ConfigError) as info:
        config_from_dict(raw)
    assert "pose 'short'" in str(info.value)
    assert "pose 'wild'" in str(info.value)


def test_park_pose_must_exist() -> None:
    raw = raw_config()
    raw["shutdown"]["park_pose"] = "nowhere"
    with pytest.raises(ConfigError, match="nowhere"):
        config_from_dict(raw)


def test_non_numeric_value_is_reported() -> None:
    raw = raw_config()
    raw["joints"][2]["max_speed_dps"] = "fast"
    with pytest.raises(ConfigError, match="must be a number"):
        config_from_dict(raw)


def test_heartbeat_must_be_well_inside_timeout() -> None:
    raw = raw_config()
    raw["safety"]["heartbeat_interval_s"] = 0.4
    with pytest.raises(ConfigError, match="heartbeat"):
        config_from_dict(raw)


def test_missing_file() -> None:
    with pytest.raises(ConfigError, match="not found"):
        load_config("/nonexistent/arm.yaml")
