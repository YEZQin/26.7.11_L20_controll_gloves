import json
from pathlib import Path

import pytest

from l20_sim.recorder import FrameRecord, FrameRecorder


def make_frame(**overrides):
    values = {
        "timestamp": 1.0,
        "simulation_time": 0.5,
        "source": "test",
        "gesture_name": "张开",
        "backend": "test",
        "command20": [255.0] * 20,
        "q16_target": {"thumb_joint0": 0.1},
        "q21_target": {"thumb_joint0": 0.1},
        "q16_actual": {"thumb_joint0": 0.09},
        "q21_actual": {"thumb_joint0": 0.09},
        "q21_velocity": {"thumb_joint0": 0.0},
        "position_error": {"thumb_joint0": 0.01},
        "max_abs_velocity": 0.0,
        "tracking_rms_error": 0.01,
        "settled": True,
        "contact_points": [],
        "collision_count": 0,
        "paused": False,
        "emergency_stopped": False,
    }
    values.update(overrides)
    return FrameRecord(**values)


def test_recorder_writes_all_required_fields_as_jsonl(tmp_path: Path):
    path = tmp_path / "frames.jsonl"
    with FrameRecorder(path) as recorder:
        recorder.write(make_frame())
    payload = json.loads(path.read_text(encoding="utf-8"))
    assert set(payload) == {
        "timestamp", "simulation_time", "source", "gesture_name", "backend", "command20",
        "q16_target", "q21_target", "q16_actual", "q21_actual", "q21_velocity",
        "position_error", "max_abs_velocity", "tracking_rms_error", "settled",
        "contact_points", "collision_count", "paused", "emergency_stopped",
    }
    assert payload["gesture_name"] == "张开"


def test_recorder_rejects_non_finite_json(tmp_path: Path):
    path = tmp_path / "frames.jsonl"
    with FrameRecorder(path) as recorder:
        with pytest.raises(ValueError, match="JSON"):
            recorder.write(make_frame(timestamp=float("nan")))
