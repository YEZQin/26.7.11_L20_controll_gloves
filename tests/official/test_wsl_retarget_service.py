from __future__ import annotations

import json
from itertools import pairwise
from pathlib import Path

import numpy as np
import pytest

import l20_official.wsl_retarget_service as wsl_retarget_service
from l20_official.protocol import (
    SDK_L20_MAXIMUMS,
    SDK_L20_MINIMUMS,
    SDK_URDF_JOINT_TO_SLOT,
)
from l20_official.retarget_geometry import (
    RobotVectorGeometry,
    aligned_vector_reference,
    palm_local_vector_directions,
)
from l20_official.wsl_retarget_service import (
    CAMERA_LOW_PASS_ALPHA,
    ProtocolError,
    RetargetingService,
    load_vector_config,
    parse_request,
    retarget_once,
    zero_nearest_target_qpos,
)


ROOT = Path(__file__).parents[2]


def valid_landmarks() -> list[list[float]]:
    points = np.zeros((21, 3), dtype=np.float32)
    points[1:5] = (
        (0.60, 0.00, 0.25), (0.82, 0.03, 0.55),
        (0.96, 0.08, 0.86), (1.02, 0.14, 1.15),
    )
    for indices, lateral, forward in (
        ((5, 6, 7, 8), 0.48, 0.55),
        ((9, 10, 11, 12), 0.00, 0.62),
        ((13, 14, 15, 16), -0.40, 0.56),
        ((17, 18, 19, 20), -0.72, 0.46),
    ):
        for offset, index in enumerate(indices):
            points[index] = (
                lateral - 0.015 * offset * np.sign(lateral),
                0.035 * offset,
                forward + 0.34 * offset,
            )
    return points.tolist()


def robot_geometry() -> RobotVectorGeometry:
    return RobotVectorGeometry(
        np.asarray(((1, 0, 0), (0, -1, 0), (0, 0, 1)), dtype=float),
        np.linspace(0.04, 0.085, 10),
        np.tile(np.asarray((0.0, 0.0, 1.0)), (10, 1)),
    )


def neutral_directions() -> np.ndarray:
    return palm_local_vector_directions(
        valid_landmarks(), FakeOptimizer.target_link_human_indices, "right"
    )


def test_each_config_targets_exact_official_q16_and_links() -> None:
    for hand in ("left", "right"):
        config = load_vector_config(hand, ROOT)
        assert tuple(config["target_joint_names"]) == tuple(SDK_URDF_JOINT_TO_SLOT)
        assert np.asarray(config["target_link_human_indices"]).shape == (2, 10)
        assert config["type"] == "vector"
        assert Path(config["urdf_path"]).name == f"linkerhand_l20_{hand}.urdf"


def test_both_camera_configs_use_the_responsive_low_pass_alpha() -> None:
    assert CAMERA_LOW_PASS_ALPHA == pytest.approx(0.35)
    for hand in ("left", "right"):
        assert load_vector_config(hand, ROOT)["low_pass_alpha"] == pytest.approx(
            CAMERA_LOW_PASS_ALPHA
        )


def test_camera_filter_reaches_ninety_percent_within_six_frames() -> None:
    value = 0.0
    samples = []
    for _ in range(6):
        value += CAMERA_LOW_PASS_ALPHA * (1.0 - value)
        samples.append(value)

    assert samples[-1] >= 0.90
    assert all(left <= right <= 1.0 for left, right in pairwise(samples))


def test_vector_config_rejects_slower_camera_filter(
    monkeypatch: pytest.MonkeyPatch, tmp_path: Path
) -> None:
    payload = json.loads(
        (ROOT / "config" / "dex_l20_right.yaml").read_text(encoding="utf-8")
    )
    payload["retargeting"]["low_pass_alpha"] = 0.2
    invalid = tmp_path / "dex_l20_right.yaml"
    invalid.write_text(json.dumps(payload), encoding="utf-8")
    monkeypatch.setattr(
        wsl_retarget_service, "_config_path", lambda _hand, _root: invalid
    )

    with pytest.raises(ValueError, match="low_pass_alpha"):
        load_vector_config("right", ROOT)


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
        self.output = np.arange(16, dtype=float) / 10.0

    def retarget(self, reference: np.ndarray) -> np.ndarray:
        self.reference = reference
        return self.output.copy()


def test_retarget_response_is_named_in_official_order() -> None:
    engine = FakeRetargeting()
    service = RetargetingService(
        "right", engine, tuple(SDK_URDF_JOINT_TO_SLOT), robot_geometry(),
        neutral_directions(),
    )
    response = retarget_once(
        service,
        {"type": "retarget", "sequence": 2, "timestamp": 1.0, "hand": "right", "landmarks": valid_landmarks()},
    )
    assert response["type"] == "result"
    assert tuple(response["q16"]) == tuple(SDK_URDF_JOINT_TO_SLOT)
    assert engine.reference is not None and engine.reference.shape == (10, 3)


def test_first_frame_uses_urdf_aligned_reference_without_calibration() -> None:
    engine = FakeRetargeting()
    geometry = robot_geometry()
    service = RetargetingService(
        "right", engine, tuple(SDK_URDF_JOINT_TO_SLOT), geometry,
        neutral_directions(),
    )

    response = retarget_once(
        service,
        {
            "type": "retarget", "sequence": 0, "timestamp": 0.01,
            "hand": "right", "landmarks": valid_landmarks(),
        },
    )

    expected = aligned_vector_reference(
        valid_landmarks(), FakeOptimizer.target_link_human_indices, geometry, "right",
        human_neutral_directions=neutral_directions(),
    )
    np.testing.assert_allclose(engine.reference, expected, atol=1e-7)
    assert response["sequence"] == 0


def test_retarget_clamps_each_named_joint_to_official_limits() -> None:
    engine = FakeRetargeting()
    engine.output = np.asarray(
        [(-10.0 if index % 2 == 0 else 10.0) for index in range(16)],
        dtype=float,
    )
    service = RetargetingService(
        "left", engine, tuple(SDK_URDF_JOINT_TO_SLOT), robot_geometry(),
        neutral_directions(),
    )

    response = retarget_once(
        service,
        {
            "type": "retarget", "sequence": 1, "timestamp": 0.02,
            "hand": "left", "landmarks": valid_landmarks(),
        },
    )

    for index, (name, slot) in enumerate(SDK_URDF_JOINT_TO_SLOT.items()):
        expected = (
            SDK_L20_MINIMUMS["left"][slot]
            if index % 2 == 0
            else SDK_L20_MAXIMUMS["left"][slot]
        )
        assert response["q16"][name] == pytest.approx(expected)


def test_degenerate_palm_is_a_protocol_error_not_a_command() -> None:
    service = RetargetingService(
        "right", FakeRetargeting(), tuple(SDK_URDF_JOINT_TO_SLOT), robot_geometry(),
        neutral_directions(),
    )
    with pytest.raises(ProtocolError, match="degenerate palm"):
        retarget_once(
            service,
            {
                "type": "retarget", "sequence": 1, "timestamp": 0.02,
                "hand": "right", "landmarks": np.zeros((21, 3)).tolist(),
            },
        )


def test_config_files_are_json_compatible_yaml() -> None:
    for hand in ("left", "right"):
        raw = json.loads((ROOT / "config" / f"dex_l20_{hand}.yaml").read_text(encoding="utf-8"))
        assert "retargeting" in raw


@pytest.mark.parametrize("hand", ["left", "right"])
def test_optimizer_warm_start_is_official_zero_nearest_pose(hand: str) -> None:
    names = tuple(SDK_URDF_JOINT_TO_SLOT)
    qpos = zero_nearest_target_qpos(hand, names)

    assert qpos.shape == (16,)
    for index, name in enumerate(names):
        slot = SDK_URDF_JOINT_TO_SLOT[name]
        expected = min(
            SDK_L20_MAXIMUMS[hand][slot],
            max(SDK_L20_MINIMUMS[hand][slot], 0.0),
        )
        assert qpos[index] == pytest.approx(expected)
    if hand == "left":
        assert qpos[names.index("thumb_joint1")] == pytest.approx(0.122)

