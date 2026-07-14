from __future__ import annotations

import json

import pytest

from l20_official.dashboard_model import DashboardReducer, DashboardState
from l20_official.tactile import parse_sdk_tactile_json


def tactile_frame(timestamp: float):
    matrix = [[0] * 6 for _ in range(12)]
    return parse_sdk_tactile_json(json.dumps([matrix] * 5), "right", timestamp)


def test_reserved_sliders_are_visible_but_disabled() -> None:
    state = DashboardState.initial("right")
    assert len(state.sliders) == 20
    assert tuple(item.enabled for item in state.sliders[11:15]) == (False, False, False, False)
    assert state.hardware_output_enabled is False


def test_dashboard_state_records_camera_input_mode() -> None:
    assert DashboardState.initial("right", input_mode="camera").input_mode == "camera"
    assert DashboardState.initial("right").input_mode == "manual"


def test_tactile_stale_after_half_second() -> None:
    reducer = DashboardReducer(DashboardState.initial("right"))
    reducer.apply_tactile(tactile_frame(timestamp=1.0))
    assert not reducer.tick(1.5).tactile_stale
    assert reducer.tick(1.501).tactile_stale


def test_glove_diagnostics_expose_latency_and_drops() -> None:
    reducer = DashboardReducer(DashboardState.initial("right"))
    state = reducer.apply_glove_diagnostics(sequence=8, received_at=2.0, source_timestamp=1.98)
    state = reducer.apply_glove_diagnostics(sequence=12, received_at=2.1, source_timestamp=2.08)
    assert state.glove_latency_ms == pytest.approx(20.0)
    assert state.glove_dropped == 3


def test_slider_event_normalizes_reserved_slots() -> None:
    reducer = DashboardReducer(DashboardState.initial("left"))
    command = reducer.slider_event(0, 42)
    assert command.values[0] == 42
    assert command.values[11:15] == (255.0,) * 4
    with pytest.raises(ValueError, match="reserved"):
        reducer.slider_event(12, 10)
