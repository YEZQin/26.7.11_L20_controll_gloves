from __future__ import annotations

from dataclasses import replace
import json
import math
from pathlib import Path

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


def _frame(rotations: dict[int, tuple[float, float, float, float]] | None = None, *, counter: int = 0) -> SpringVrFrame:
    values = [IDENTITY] * 48
    for bone, rotation in (rotations or {}).items():
        values[bone] = rotation
    return SpringVrFrame(
        received_at=counter / 90.0,
        device_id=2,
        id_quantity=1,
        command=0,
        coordinate_space="local",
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
