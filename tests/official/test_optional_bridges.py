from __future__ import annotations

import sys

import pytest

from l20_official.ros2_bridge import Ros2InputBridge, Ros2TopicConfig, ros2_available
from l20_official.vision import UnconfiguredVisionSource


def test_ros2_unavailable_does_not_break_default_import(monkeypatch) -> None:
    monkeypatch.setitem(sys.modules, "rclpy", None)
    assert not ros2_available()
    with pytest.raises(RuntimeError, match="rclpy"):
        Ros2InputBridge(Ros2TopicConfig.for_hand("right")).start()


def test_topic_config_uses_official_sdk_names_and_sim_state_only() -> None:
    topics = Ros2TopicConfig.for_hand("left")
    assert topics.raw_command == "/cb_left_hand_control_cmd"
    assert topics.arc_command == "/cb_left_hand_control_cmd_arc"
    assert topics.matrix == "/cb_left_hand_matrix_touch"
    assert topics.simulated_state == "/cb_left_hand_state_sim"
    assert not hasattr(topics, "hardware_publisher")


def test_unconfigured_vision_is_explicit() -> None:
    frame = UnconfiguredVisionSource().latest()
    assert frame.available is False
    assert frame.image_rgb is None
    assert "官方 SDK 未提供" in frame.status
