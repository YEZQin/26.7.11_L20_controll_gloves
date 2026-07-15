from __future__ import annotations

from dataclasses import replace
import json
import math
from pathlib import Path

import numpy as np
import pytest

from l20_official.springvr_calibration import (
    CalibrationStage,
    SpringVrCalibration,
    SpringVrCalibrationSession,
)
from l20_official.springvr_protocol import SpringVrFrame
from l20_official.springvr_retargeting import SpringVrRetargeter


IDENTITY = (0.0, 0.0, 0.0, 1.0)
FINGER_BONES = tuple(range(18, 33))
PROXIMAL_BONES = (18, 21, 24, 27, 30)


def _axis_angle(axis: tuple[float, float, float], angle: float) -> tuple[float, float, float, float]:
    length = math.sqrt(sum(component * component for component in axis))
    scale = math.sin(angle / 2.0) / length
    return (
        axis[0] * scale,
        axis[1] * scale,
        axis[2] * scale,
        math.cos(angle / 2.0),
    )


def _rotation_vector(x: float, y: float, z: float) -> tuple[float, float, float, float]:
    angle = math.sqrt(x * x + y * y + z * z)
    return IDENTITY if angle == 0.0 else _axis_angle((x, y, z), angle)


def _frame(
    rotations: dict[int, tuple[float, float, float, float]] | None = None,
    *,
    counter: int = 0,
    device_id: int = 2,
    coordinate_space: str = "local",
) -> SpringVrFrame:
    values = [IDENTITY] * 48
    for bone, rotation in (rotations or {}).items():
        values[bone] = rotation
    return SpringVrFrame(
        received_at=counter / 90.0,
        device_id=device_id,
        id_quantity=1,
        command=0,
        coordinate_space=coordinate_space,
        positions=((0.0, 0.0, 0.0),) * 8,
        blendshapes=(0.0,) * 53,
        rotations=tuple(values),
        counter=counter,
    )


@pytest.fixture
def presets() -> dict[str, list[float]]:
    payload = json.loads(Path("data/official_presets.json").read_text(encoding="utf-8"))
    return payload["presets"]


def _open_frames(count: int = 30) -> list[SpringVrFrame]:
    return [_frame(counter=index) for index in range(count)]


def _fist_frames(angle: float = 0.8, count: int = 30) -> list[SpringVrFrame]:
    rotations = {bone: _axis_angle((1.0, 0.0, 0.0), angle) for bone in FINGER_BONES}
    return [_frame(rotations, counter=index) for index in range(count)]


def _side_frames(count: int = 60) -> list[SpringVrFrame]:
    frames = []
    for index in range(count):
        phase = 2.0 * math.pi * index / count
        primary = 0.3 * math.cos(phase)
        opposition = 0.2 * math.sin(phase)
        rotations = {bone: _rotation_vector(0.0, 0.25 * math.cos(phase), 0.0) for bone in PROXIMAL_BONES[1:]}
        rotations[18] = _rotation_vector(0.0, primary, opposition)
        frames.append(_frame(rotations, counter=index))
    return frames


def _side_frames_with_known_signals(
    *,
    ordinary: np.ndarray | None = None,
    opposition: np.ndarray | None = None,
) -> list[SpringVrFrame]:
    if ordinary is None and opposition is None:
        raise ValueError("at least one known side signal is required")
    if ordinary is not None:
        count = len(ordinary)
    else:
        assert opposition is not None
        count = len(opposition)
    if ordinary is not None and opposition is not None and len(ordinary) != len(opposition):
        raise ValueError("known side signals must have equal lengths")
    frames = _side_frames(count)
    thumb_primary: np.ndarray | None = None
    if opposition is not None:
        centered_opposition = opposition - np.mean(opposition)
        seed = np.cos(2.0 * math.pi * np.arange(count) / count)
        seed -= np.mean(seed)
        seed -= (
            np.dot(seed, centered_opposition)
            / np.dot(centered_opposition, centered_opposition)
            * centered_opposition
        )
        thumb_primary = 0.8 * seed / np.max(np.abs(seed))
    result = []
    for index, frame in enumerate(frames):
        rotations = list(frame.rotations)
        if ordinary is not None:
            rotations[21] = _rotation_vector(0.0, float(ordinary[index]), 0.0)
        if opposition is not None:
            assert thumb_primary is not None
            rotations[18] = _rotation_vector(
                0.0,
                float(thumb_primary[index]),
                float(opposition[index]),
            )
        result.append(replace(frame, rotations=tuple(rotations)))
    return result


def _calibration(presets: dict[str, list[float]]) -> SpringVrCalibration:
    session = SpringVrCalibrationSession("right", presets)
    session.capture(CalibrationStage.OPEN, _open_frames())
    session.capture(CalibrationStage.FIST, _fist_frames())
    session.capture(CalibrationStage.SIDE, _side_frames())
    return session.finish(device_id=2, coordinate_space="local", sdk_fingerprint="abc")


def test_session_rejects_too_few_and_unstable_open_frames(presets: dict[str, list[float]]) -> None:
    session = SpringVrCalibrationSession("right", presets)
    with pytest.raises(ValueError, match="at least 20"):
        session.capture(CalibrationStage.OPEN, _open_frames(19))

    unstable = [
        _frame({bone: _axis_angle((1.0, 0.0, 0.0), 0.12 * (-1) ** index) for bone in FINGER_BONES}, counter=index)
        for index in range(30)
    ]
    with pytest.raises(ValueError, match="open.*unstable"):
        session.capture(CalibrationStage.OPEN, unstable)


@pytest.mark.parametrize(
    ("times", "match"),
    [
        ([index / 90.0 for index in range(29)] + [float("nan")], "finite"),
        ([index / 90.0 for index in range(29)] + [28 / 90.0], "strictly increasing"),
        ([index / 90.0 for index in range(29)] + [1.0], "150 ms"),
        ([sum((0.005 if i % 2 == 0 else 0.050) for i in range(index)) for index in range(30)], "jitter"),
    ],
)
def test_capture_rejects_bad_calibration_timing(
    presets: dict[str, list[float]], times: list[float], match: str
) -> None:
    session = SpringVrCalibrationSession("right", presets)
    frames = [replace(frame, received_at=times[index]) for index, frame in enumerate(_open_frames())]
    with pytest.raises(ValueError, match=match):
        session.capture(CalibrationStage.OPEN, frames)


@pytest.mark.parametrize("fps", [30.0, 90.0, 120.0])
def test_capture_accepts_reasonable_stable_frame_rates(
    presets: dict[str, list[float]], fps: float
) -> None:
    session = SpringVrCalibrationSession("right", presets)
    frames = [replace(frame, received_at=index / fps) for index, frame in enumerate(_open_frames())]
    session.capture(CalibrationStage.OPEN, frames)


def test_stability_accepts_005_rad_boundary_and_rejects_0051(presets: dict[str, list[float]]) -> None:
    session = SpringVrCalibrationSession("right", presets)
    at_boundary = [
        _frame({bone: _axis_angle((1.0, 0.0, 0.0), 0.05 * (-1) ** index) for bone in FINGER_BONES}, counter=index)
        for index in range(30)
    ]
    session.capture(CalibrationStage.OPEN, at_boundary)

    outside_boundary = [
        _frame({bone: _axis_angle((1.0, 0.0, 0.0), 0.051 * (-1) ** index) for bone in FINGER_BONES}, counter=index)
        for index in range(30)
    ]
    with pytest.raises(ValueError, match="open.*bone 18.*unstable"):
        session.capture(CalibrationStage.OPEN, outside_boundary)

    with pytest.raises(ValueError, match="right_thumb_proximal"):
        session.capture(CalibrationStage.OPEN, outside_boundary)


def test_session_rejects_insufficient_flex_and_thumb_opposition_spans(presets: dict[str, list[float]]) -> None:
    session = SpringVrCalibrationSession("right", presets)
    session.capture(CalibrationStage.OPEN, _open_frames())
    with pytest.raises(ValueError, match="flex span.*0.15"):
        session.capture(CalibrationStage.FIST, _fist_frames(angle=0.1))

    session.capture(CalibrationStage.FIST, _fist_frames())
    one_dimensional_thumb = _side_frames()
    one_dimensional_thumb = [
        replace(frame, rotations=tuple(
            _rotation_vector(0.0, 0.3 * math.cos(2.0 * math.pi * index / len(one_dimensional_thumb)), 0.0)
            if bone == 18 else rotation
            for bone, rotation in enumerate(frame.rotations)
        ))
        for index, frame in enumerate(one_dimensional_thumb)
    ]
    with pytest.raises(ValueError, match="thumb opposition/slot10 span insufficient"):
        session.capture(CalibrationStage.SIDE, one_dimensional_thumb)


def test_flex_span_accepts_015_rad_boundary_and_rejects_0149(presets: dict[str, list[float]]) -> None:
    session = SpringVrCalibrationSession("right", presets)
    session.capture(CalibrationStage.OPEN, _open_frames())
    session.capture(CalibrationStage.FIST, _fist_frames(angle=0.15))

    below_boundary = SpringVrCalibrationSession("right", presets)
    below_boundary.capture(CalibrationStage.OPEN, _open_frames())
    with pytest.raises(ValueError, match="flex span.*0.15"):
        below_boundary.capture(CalibrationStage.FIST, _fist_frames(angle=0.149))


def test_side_endpoints_use_robust_percentiles_instead_of_single_frame_extremes(
    presets: dict[str, list[float]],
) -> None:
    baseline = _calibration(presets)
    outlier_frames = _side_frames()
    outlier_frames[0] = replace(
        outlier_frames[0],
        rotations=tuple(
            _rotation_vector(0.0, 2.0, 0.0) if bone == 21 else rotation
            for bone, rotation in enumerate(outlier_frames[0].rotations)
        ),
    )
    session = SpringVrCalibrationSession("right", presets)
    session.capture(CalibrationStage.OPEN, _open_frames())
    session.capture(CalibrationStage.FIST, _fist_frames())
    session.capture(CalibrationStage.SIDE, outlier_frames)
    with_outlier = session.finish(device_id=2, coordinate_space="local", sdk_fingerprint="abc")

    baseline_slot6 = next(channel for channel in baseline.channels if channel.slot == 6)
    outlier_slot6 = next(channel for channel in with_outlier.channels if channel.slot == 6)
    assert outlier_slot6.maximum < 0.3
    assert outlier_slot6.maximum == pytest.approx(baseline_slot6.maximum, abs=0.02)


@pytest.mark.parametrize(("span", "accepted"), [(0.15, True), (0.149, False)])
def test_ordinary_side_span_boundary(
    presets: dict[str, list[float]], span: float, accepted: bool
) -> None:
    endpoint = span / 1.8
    signal = np.linspace(-endpoint, endpoint, 60)
    session = SpringVrCalibrationSession("right", presets)
    session.capture(CalibrationStage.OPEN, _open_frames())
    session.capture(CalibrationStage.FIST, _fist_frames())
    if accepted:
        session.capture(CalibrationStage.SIDE, _side_frames_with_known_signals(ordinary=signal))
    else:
        with pytest.raises(ValueError, match="bone 21 side span insufficient"):
            session.capture(CalibrationStage.SIDE, _side_frames_with_known_signals(ordinary=signal))


@pytest.mark.parametrize(("span", "accepted"), [(0.15, True), (0.149, False)])
def test_thumb_opposition_span_boundary(
    presets: dict[str, list[float]], span: float, accepted: bool
) -> None:
    endpoint = span / 1.8
    signal = np.linspace(-endpoint, endpoint, 60)
    session = SpringVrCalibrationSession("right", presets)
    session.capture(CalibrationStage.OPEN, _open_frames())
    session.capture(CalibrationStage.FIST, _fist_frames())
    if accepted:
        session.capture(CalibrationStage.SIDE, _side_frames_with_known_signals(opposition=signal))
    else:
        with pytest.raises(ValueError, match="thumb opposition/slot10 span insufficient"):
            session.capture(CalibrationStage.SIDE, _side_frames_with_known_signals(opposition=signal))


def test_side_channel_endpoints_equal_independent_5th_and_95th_quantiles(
    presets: dict[str, list[float]],
) -> None:
    ordinary = np.linspace(-0.24, 0.31, 60)
    ordinary[0], ordinary[-1] = -1.0, 1.1
    opposition = np.linspace(-0.18, 0.22, 60)
    opposition[0], opposition[-1] = -0.7, 0.8
    session = SpringVrCalibrationSession("right", presets)
    session.capture(CalibrationStage.OPEN, _open_frames())
    session.capture(CalibrationStage.FIST, _fist_frames())
    session.capture(
        CalibrationStage.SIDE,
        _side_frames_with_known_signals(ordinary=ordinary, opposition=opposition),
    )
    calibration = session.finish(device_id=2, coordinate_space="local", sdk_fingerprint="abc")
    slot6 = next(channel for channel in calibration.channels if channel.slot == 6)
    slot10 = next(channel for channel in calibration.channels if channel.slot == 10)

    for channel, known in ((slot6, ordinary), (slot10, opposition)):
        expected_low, expected_high = np.quantile(known, (0.05, 0.95))
        ten, ninety = np.quantile(known, (0.10, 0.90))
        assert channel.minimum == pytest.approx(expected_low, abs=1e-9)
        assert channel.maximum == pytest.approx(expected_high, abs=1e-9)
        assert not math.isclose(channel.minimum, float(ten), abs_tol=1e-3)
        assert not math.isclose(channel.maximum, float(ninety), abs_tol=1e-3)


@pytest.mark.parametrize(
    ("bone", "rotation", "expected_slot"),
    [
        (18, _rotation_vector(0.0, -0.15, 0.0), 5),
        (18, _rotation_vector(0.0, 0.0, -0.10), 10),
        (21, _rotation_vector(0.0, -0.10, 0.0), 6),
        (24, _rotation_vector(0.0, -0.10, 0.0), 7),
        (27, _rotation_vector(0.0, -0.10, 0.0), 8),
        (30, _rotation_vector(0.0, -0.10, 0.0), 9),
    ],
)
def test_side_principal_axes_drive_only_their_corresponding_slots(
    presets: dict[str, list[float]],
    bone: int,
    rotation: tuple[float, float, float, float],
    expected_slot: int,
) -> None:
    retargeter = SpringVrRetargeter(_calibration(presets))
    neutral = retargeter.map(_frame())
    moved = retargeter.map(_frame({bone: rotation}))
    side_slots = (5, 6, 7, 8, 9, 10)
    changed = {
        slot
        for slot in side_slots
        if not math.isclose(moved.values[slot], neutral.values[slot], abs_tol=1e-9)
    }
    assert changed == {expected_slot}


@pytest.mark.parametrize(
    ("frames", "match"),
    [
        ([replace(frame, device_id=3) for frame in _fist_frames()], "device_id"),
        ([replace(frame, coordinate_space="world") for frame in _fist_frames()], "coordinate_space"),
    ],
)
def test_capture_rejects_sample_identity_mismatch_without_recording_stage(
    presets: dict[str, list[float]], frames: list[SpringVrFrame], match: str
) -> None:
    session = SpringVrCalibrationSession("right", presets)
    session.capture(CalibrationStage.OPEN, _open_frames())
    with pytest.raises(ValueError, match=match):
        session.capture(CalibrationStage.FIST, frames)
    with pytest.raises(ValueError, match="fist calibration must be captured first"):
        session.capture(CalibrationStage.SIDE, _side_frames())


def test_first_out_of_order_capture_does_not_bind_sample_identity(
    presets: dict[str, list[float]],
) -> None:
    session = SpringVrCalibrationSession("right", presets)
    with pytest.raises(ValueError, match="open calibration must be captured first"):
        session.capture(CalibrationStage.FIST, _fist_frames())
    replacement_open = [
        replace(frame, device_id=3, coordinate_space="world") for frame in _open_frames()
    ]
    session.capture(CalibrationStage.OPEN, replacement_open)


def test_first_unstable_open_does_not_bind_sample_identity(
    presets: dict[str, list[float]],
) -> None:
    session = SpringVrCalibrationSession("right", presets)
    unstable = [
        _frame(
            {bone: _axis_angle((1.0, 0.0, 0.0), 0.06 * (-1) ** index) for bone in FINGER_BONES},
            counter=index,
        )
        for index in range(30)
    ]
    with pytest.raises(ValueError, match="open.*unstable"):
        session.capture(CalibrationStage.OPEN, unstable)
    replacement_open = [
        replace(frame, device_id=3, coordinate_space="world") for frame in _open_frames()
    ]
    session.capture(CalibrationStage.OPEN, replacement_open)


@pytest.mark.parametrize(
    ("device_id", "coordinate_space", "match"),
    [(3, "local", "device_id"), (2, "world", "coordinate_space")],
)
def test_finish_rejects_identity_different_from_captured_samples(
    presets: dict[str, list[float]], device_id: int, coordinate_space: str, match: str
) -> None:
    session = SpringVrCalibrationSession("right", presets)
    session.capture(CalibrationStage.OPEN, _open_frames())
    session.capture(CalibrationStage.FIST, _fist_frames())
    session.capture(CalibrationStage.SIDE, _side_frames())
    with pytest.raises(ValueError, match=match):
        session.finish(device_id=device_id, coordinate_space=coordinate_space, sdk_fingerprint="abc")


def test_staged_calibration_maps_open_fist_side_channels_and_round_trips(
    presets: dict[str, list[float]], tmp_path: Path
) -> None:
    calibration = _calibration(presets)
    assert tuple(channel.slot for channel in calibration.channels) == (
        0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 15, 16, 17, 18, 19
    )

    open_frame = _open_frames(1)[0]
    fist_frame = _fist_frames(count=1)[0]
    command_open = SpringVrRetargeter(calibration).map(open_frame)
    command_fist = SpringVrRetargeter(calibration).map(fist_frame)
    assert command_open.values[0:5] == pytest.approx((255, 255, 255, 255, 255), abs=2)
    assert command_fist.values[0:5] == pytest.approx((40, 0, 0, 0, 0), abs=2)
    assert command_fist.values[11:15] == (255.0,) * 4
    assert all(0.0 <= value <= 255.0 for value in command_fist.values)

    path = tmp_path / "device-2-right.json"
    calibration.save(path)
    assert SpringVrCalibration.load(path) == calibration


def test_quaternion_sign_flip_does_not_change_mapping(presets: dict[str, list[float]]) -> None:
    calibration = _calibration(presets)
    frame = _side_frames(1)[0]
    flipped = replace(frame, rotations=tuple(tuple(-value for value in q) for q in frame.rotations))
    retargeter = SpringVrRetargeter(calibration)
    assert retargeter.map(flipped) == retargeter.map(frame)


@pytest.mark.parametrize(
    ("presets", "match"),
    [
        ({"张开": [255.0] * 20}, "握拳"),
        ({"张开": [255.0] * 19, "握拳": [0.0] * 20}, "20"),
        ({"张开": [255.0] * 20, "握拳": [0.0] * 19 + [math.nan]}, "finite"),
    ],
)
def test_session_validates_official_presets(presets: dict[str, list[float]], match: str) -> None:
    with pytest.raises(ValueError, match=match):
        SpringVrCalibrationSession("right", presets)


def test_load_rejects_non_finite_json_numbers(presets: dict[str, list[float]], tmp_path: Path) -> None:
    path = tmp_path / "calibration.json"
    _calibration(presets).save(path)
    path.write_text(path.read_text(encoding="utf-8").replace('"weight": 1.0', '"weight": NaN', 1), encoding="utf-8")
    with pytest.raises(ValueError, match="finite"):
        SpringVrCalibration.load(path)


def test_retargeter_clamps_every_channel_and_preserves_reserved_slots(presets: dict[str, list[float]]) -> None:
    calibration = _calibration(presets)
    extreme = _frame({bone: _rotation_vector(8.0, -8.0, 8.0) for bone in FINGER_BONES})
    command = SpringVrRetargeter(calibration).map(extreme)
    assert all(0.0 <= value <= 255.0 for value in command.values)
    assert command.values[11:15] == (255.0,) * 4
