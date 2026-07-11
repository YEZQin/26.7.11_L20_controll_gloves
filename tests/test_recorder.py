import json
from pathlib import Path

import pytest

from l20_sim.recorder import FrameRecord, FrameRecorder


def test_recorder_writes_all_required_fields_as_jsonl(tmp_path: Path):
    path = tmp_path / "frames.jsonl"
    frame = FrameRecord(
        timestamp=1.0,
        simulation_time=0.5,
        source="test",
        gesture_name="张开",
        command20=[255.0] * 20,
        q16_target={"thumb_joint0": 0.1},
        q16_actual={"thumb_joint0": 0.09},
        q21_actual={"thumb_joint0": 0.09},
        position_error={"thumb_joint0": 0.01},
        contact_points=[],
        collision_count=0,
        paused=False,
        emergency_stopped=False,
    )
    with FrameRecorder(path) as recorder:
        recorder.write(frame)
    payload = json.loads(path.read_text(encoding="utf-8"))
    assert set(payload) == {
        "timestamp", "simulation_time", "source", "gesture_name", "command20",
        "q16_target", "q16_actual", "q21_actual", "position_error",
        "contact_points", "collision_count", "paused", "emergency_stopped",
    }
    assert payload["gesture_name"] == "张开"


def test_recorder_rejects_non_finite_json(tmp_path: Path):
    path = tmp_path / "frames.jsonl"
    frame = FrameRecord(
        timestamp=float("nan"), simulation_time=0.0, source="test", gesture_name="bad",
        command20=[0.0] * 20, q16_target={}, q16_actual={}, q21_actual={},
        position_error={}, contact_points=[], collision_count=0,
        paused=False, emergency_stopped=False,
    )
    with FrameRecorder(path) as recorder:
        with pytest.raises(ValueError, match="JSON"):
            recorder.write(frame)
