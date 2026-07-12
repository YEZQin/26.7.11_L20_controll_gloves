from __future__ import annotations

import json
from pathlib import Path

import numpy as np
import pytest

from l20_official.tactile import (
    ContactSample,
    PalmStatus,
    SimulatedTactileSource,
    TactileReplay,
    display_matrix,
    parse_sdk_tactile_json,
)


def five_matrices() -> list[list[list[float]]]:
    return [np.full((12, 6), finger, dtype=float).tolist() for finger in range(1, 6)]


def test_l20_sdk_matrix_requires_five_12_by_6_arrays() -> None:
    frame = parse_sdk_tactile_json(json.dumps(five_matrices()), hand="right", timestamp=1.0)
    assert frame.matrices["thumb"].shape == (12, 6)
    assert frame.palm_matrix is None
    assert frame.summary["thumb"].mass == pytest.approx(frame.matrices["thumb"].sum())
    assert not frame.matrices["thumb"].flags.writeable


def test_peak_row_zero_remains_top_after_display_flip() -> None:
    matrix = np.zeros((12, 6))
    matrix[0, 2] = 9
    display = display_matrix(matrix)
    assert np.unravel_index(np.argmax(display), display.shape) == (11, 2)


def test_missing_palm_is_unavailable_not_zero_pressure() -> None:
    frame = parse_sdk_tactile_json(json.dumps(five_matrices()), "left", 1.0)
    assert frame.palm_status is PalmStatus.UNAVAILABLE


def test_simulated_contact_projects_to_five_finger_matrices() -> None:
    source = SimulatedTactileSource()
    frame = source.project([ContactSample("index", 0.5, 0.5, 8.0)], "right", 2.0)
    assert frame.source == "simulated"
    assert frame.matrices["index"].sum() == pytest.approx(8.0)
    assert frame.matrices["thumb"].sum() == 0
    assert frame.summary["index"].units == "simulated_force"


def test_sample_replay_round_trips() -> None:
    path = Path(__file__).parents[2] / "data" / "tactile_sample.jsonl"
    replay = list(TactileReplay(path))
    assert len(replay) >= 2
    assert replay[0].matrices["little"].shape == (12, 6)


def test_bad_shape_is_rejected() -> None:
    matrices = five_matrices()
    matrices[0] = [[1, 2]]
    with pytest.raises(ValueError, match="12, 6"):
        parse_sdk_tactile_json(json.dumps(matrices), "right", 0.0)
