from __future__ import annotations

import json
from pathlib import Path

import numpy as np
import pytest

from l20_official.protocol import SDK_URDF_JOINT_TO_SLOT
from l20_official.wsl_retarget_service import (
    ProtocolError,
    RetargetingService,
    load_vector_config,
    parse_request,
    retarget_once,
)


ROOT = Path(__file__).parents[2]


def valid_landmarks() -> list[list[float]]:
    return [[i / 100.0, -i / 200.0, i / 300.0] for i in range(21)]


def test_each_config_targets_exact_official_q16_and_links() -> None:
    for hand in ("left", "right"):
        config = load_vector_config(hand, ROOT)
        assert tuple(config["target_joint_names"]) == tuple(SDK_URDF_JOINT_TO_SLOT)
        assert np.asarray(config["target_link_human_indices"]).shape == (2, 10)
        assert config["type"] == "vector"
        assert Path(config["urdf_path"]).name == f"linkerhand_l20_{hand}.urdf"


def test_request_parser_requires_matching_finite_21x3_data() -> None:
    request = {
        "type": "retarget",
        "sequence": 3,
        "timestamp": 1.5,
        "hand": "right",
        "landmarks": valid_landmarks(),
    }
    sequence, timestamp, hand, landmarks = parse_request(request, expected_hand="right")
    assert (sequence, timestamp, hand, landmarks.shape) == (3, 1.5, "right", (21, 3))
    request["landmarks"][4][2] = float("nan")
    with pytest.raises(ProtocolError, match="finite 21x3"):
        parse_request(request, expected_hand="right")


class FakeOptimizer:
    target_link_human_indices = np.asarray(
        [[1, 2, 5, 6, 9, 10, 13, 14, 17, 18], [4, 4, 8, 8, 12, 12, 16, 16, 20, 20]]
    )


class FakeRetargeting:
    optimizer = FakeOptimizer()
    joint_names = list(SDK_URDF_JOINT_TO_SLOT)

    def __init__(self) -> None:
        self.reference: np.ndarray | None = None

    def retarget(self, reference: np.ndarray) -> np.ndarray:
        self.reference = reference
        return np.arange(16, dtype=float) / 10.0


def test_retarget_response_is_named_in_official_order() -> None:
    engine = FakeRetargeting()
    service = RetargetingService("right", engine, tuple(SDK_URDF_JOINT_TO_SLOT))
    response = retarget_once(
        service,
        {"type": "retarget", "sequence": 2, "timestamp": 1.0, "hand": "right", "landmarks": valid_landmarks()},
    )
    assert response["type"] == "result"
    assert tuple(response["q16"]) == tuple(SDK_URDF_JOINT_TO_SLOT)
    assert engine.reference is not None and engine.reference.shape == (10, 3)


def test_config_files_are_json_compatible_yaml() -> None:
    for hand in ("left", "right"):
        raw = json.loads((ROOT / "config" / f"dex_l20_{hand}.yaml").read_text(encoding="utf-8"))
        assert "retargeting" in raw

