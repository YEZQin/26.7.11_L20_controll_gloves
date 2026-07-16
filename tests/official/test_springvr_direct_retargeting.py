from __future__ import annotations

import math

import pytest

from l20_official.protocol import (
    OfficialCommand20,
    OfficialL20Mapper,
    SDK_URDF_JOINT_TO_SLOT,
)
from l20_official.springvr_direct_retargeting import SpringVrDirectRetargeter
from l20_official.springvr_protocol import SpringVrFrame


IDENTITY = (0.0, 0.0, 0.0, 1.0)


def _axis_angle(
    axis: tuple[float, float, float], angle: float
) -> tuple[float, float, float, float]:
    half = angle / 2.0
    scale = math.sin(half)
    return axis[0] * scale, axis[1] * scale, axis[2] * scale, math.cos(half)


def _frame(
    *,
    rotations: tuple[tuple[float, float, float, float], ...] = (IDENTITY,) * 48,
    device_id: int = 1,
    coordinate_space: str = "local",
    counter: int = 1,
    received_at: float = 1.0,
) -> SpringVrFrame:
    return SpringVrFrame(
        received_at=received_at,
        device_id=device_id,
        id_quantity=1,
        command=0,
        coordinate_space=coordinate_space,
        positions=((0.0, 0.0, 0.0),) * 8,
        blendshapes=(0.0,) * 53,
        rotations=rotations,
        counter=counter,
    )


def _rotations(
    values: dict[int, tuple[float, float, float, float]],
) -> tuple[tuple[float, float, float, float], ...]:
    result = [IDENTITY] * 48
    for index, rotation in values.items():
        result[index] = rotation
    return tuple(result)


def test_default_sdk_reference_is_immediately_mappable() -> None:
    retargeter = SpringVrDirectRetargeter("left")

    result = retargeter.map(_frame())

    assert result.command.values[11:15] == (255.0,) * 4
    assert tuple(item.name for item in result.joints) == tuple(
        SDK_URDF_JOINT_TO_SLOT
    )
    assert all(0.0 <= item.normalized <= 1.0 for item in result.joints)
    assert result.finger_flexion == pytest.approx((0.0,) * 5)
    assert retargeter.neutral_source == "sdk_default"


def test_left_index_local_rotations_drive_proximal_and_distal_flexion() -> None:
    retargeter = SpringVrDirectRetargeter("left")
    frame = _frame(
        rotations=_rotations(
            {
                36: _axis_angle((1.0, 0.0, 0.0), 1.0),
                37: _axis_angle((1.0, 0.0, 0.0), 0.8),
                38: _axis_angle((1.0, 0.0, 0.0), 0.6),
            }
        )
    )

    result = retargeter.map(frame)
    q16 = OfficialL20Mapper.for_hand("left").to_q16(result.command)

    assert q16["index_joint1"] > 0.8
    assert q16["index_joint2"] > 0.5
    assert result.finger_flexion[1] > 0.5


@pytest.mark.parametrize(
    ("hand", "first_bone"),
    (("right", 18), ("left", 33)),
)
def test_selected_hand_five_finger_groups_map_without_initialization(
    hand: str, first_bone: int
) -> None:
    values = {
        bone: _axis_angle((1.0, 0.0, 0.0), 0.9)
        for bone in range(first_bone, first_bone + 15)
    }
    retargeter = SpringVrDirectRetargeter(hand)

    result = retargeter.map(_frame(rotations=_rotations(values)))

    assert all(value > 0.45 for value in result.finger_flexion)
    assert len(result.joints) == 16


def test_lateral_projection_is_mirrored_between_hands() -> None:
    left = SpringVrDirectRetargeter("left").map(
        _frame(rotations=_rotations({36: _axis_angle((0.0, 0.0, 1.0), 0.2)}))
    )
    right = SpringVrDirectRetargeter("right").map(
        _frame(rotations=_rotations({21: _axis_angle((0.0, 0.0, 1.0), 0.2)}))
    )

    assert left.lateral[1] == pytest.approx(-right.lateral[1])
    assert abs(left.lateral[1]) > 0.1


def test_thumb_proximal_secondary_rotation_drives_opposition() -> None:
    retargeter = SpringVrDirectRetargeter("left")
    result = retargeter.map(
        _frame(rotations=_rotations({33: _axis_angle((0.0, 0.0, 1.0), 0.7)}))
    )
    q16 = OfficialL20Mapper.for_hand("left").to_q16(result.command)

    assert result.lateral[0] > 0.2
    assert q16["thumb_joint1"] > 0.3


def test_direct_mapping_clamps_and_reports_saturation() -> None:
    retargeter = SpringVrDirectRetargeter("left")
    result = retargeter.map(
        _frame(rotations=_rotations({36: _axis_angle((1.0, 0.0, 0.0), 3.0)}))
    )
    metrics = {item.name: item for item in result.joints}
    q16 = OfficialL20Mapper.for_hand("left").to_q16(result.command)

    assert q16["index_joint1"] == pytest.approx(1.4)
    assert metrics["index_joint1"].normalized == pytest.approx(1.0)
    assert metrics["index_joint1"].saturated


def test_direct_mapping_rejects_wrong_rotation_count() -> None:
    retargeter = SpringVrDirectRetargeter("left")

    with pytest.raises(ValueError, match="48 rotations"):
        retargeter.map(_frame(rotations=(IDENTITY,) * 47))


def _open_zero_frames(
    *,
    rotation: tuple[float, float, float, float] = IDENTITY,
    device_id: int = 1,
    coordinate_space: str = "local",
) -> list[SpringVrFrame]:
    return [
        _frame(
            rotations=_rotations({36: rotation}),
            device_id=device_id,
            coordinate_space=coordinate_space,
            counter=index + 1,
            received_at=1.0 + index / 30.0,
        )
        for index in range(30)
    ]


def test_stable_open_zero_atomically_replaces_session_reference() -> None:
    retargeter = SpringVrDirectRetargeter("left")
    frames = _open_zero_frames(rotation=_axis_angle((1.0, 0.0, 0.0), 0.4))

    retargeter.apply_open_zero(frames)

    assert retargeter.neutral_source == "session_open_zero"
    assert retargeter.map(frames[-1]).finger_flexion[1] < 0.01


@pytest.mark.parametrize("hand", ["left", "right"])
def test_open_zero_maps_to_official_open_baseline(hand: str) -> None:
    retargeter = SpringVrDirectRetargeter(hand)
    frames = [
        _frame(counter=index + 1, received_at=1.0 + index / 30.0)
        for index in range(30)
    ]

    retargeter.apply_open_zero(frames)

    actual = OfficialL20Mapper.for_hand(hand).to_q16(
        retargeter.map(frames[-1]).command
    )
    expected = OfficialL20Mapper.for_hand(hand).to_q16(
        OfficialCommand20.from_values(
            (255, 255, 255, 255, 255, 255, 10, 100, 180, 240,
             245, 255, 255, 255, 255, 255, 255, 255, 255, 255)
        )
    )
    assert actual == pytest.approx(expected)
    assert actual["thumb_joint0"] == pytest.approx(-0.297, abs=0.002)


def test_thumb_opposition_capture_learns_signed_axis_without_abduction_crosstalk() -> None:
    retargeter = SpringVrDirectRetargeter("left")
    open_frames = [
        _frame(counter=index + 1, received_at=1.0 + index / 30.0)
        for index in range(30)
    ]
    retargeter.apply_open_zero(open_frames)
    opposition_frames = [
        _frame(
            rotations=_rotations({33: _axis_angle((0.0, 1.0, 0.0), 0.7)}),
            counter=100 + index,
            received_at=3.0 + index / 30.0,
        )
        for index in range(30)
    ]

    retargeter.apply_thumb_opposition(opposition_frames)

    q16 = OfficialL20Mapper.for_hand("left").to_q16(
        retargeter.map(opposition_frames[-1]).command
    )
    assert retargeter.thumb_alignment_source == "session_thumb_opposition"
    assert retargeter.thumb_opposition_axis == pytest.approx((0.0, 1.0, 0.0))
    assert q16["thumb_joint1"] > 1.5
    assert q16["thumb_joint0"] == pytest.approx(-0.297, abs=0.002)
    assert q16["thumb_joint2"] == pytest.approx(0.0, abs=0.002)


def test_short_thumb_span_preserves_previous_axis() -> None:
    retargeter = SpringVrDirectRetargeter("left")
    open_frames = [
        _frame(counter=index + 1, received_at=1.0 + index / 30.0)
        for index in range(30)
    ]
    retargeter.apply_open_zero(open_frames)
    previous = retargeter.thumb_opposition_axis
    short_frames = [
        _frame(
            rotations=_rotations({33: _axis_angle((0.0, 1.0, 0.0), 0.05)}),
            counter=100 + index,
            received_at=3.0 + index / 30.0,
        )
        for index in range(30)
    ]

    with pytest.raises(ValueError, match="0.15 rad"):
        retargeter.apply_thumb_opposition(short_frames)

    assert retargeter.thumb_opposition_axis == previous
    assert retargeter.thumb_alignment_source == "hand_default"


def test_thumb_opposition_requires_session_open_reference() -> None:
    retargeter = SpringVrDirectRetargeter("left")

    with pytest.raises(ValueError, match="open zero"):
        retargeter.apply_thumb_opposition(_open_zero_frames())


def test_unstable_open_zero_preserves_previous_reference() -> None:
    retargeter = SpringVrDirectRetargeter("left")
    previous = retargeter.neutral_rotations
    frames = _open_zero_frames()
    frames[15:] = _open_zero_frames(
        rotation=_axis_angle((1.0, 0.0, 0.0), 0.3)
    )[15:]

    with pytest.raises(ValueError, match="stable"):
        retargeter.apply_open_zero(frames)

    assert retargeter.neutral_rotations == previous
    assert retargeter.neutral_source == "sdk_default"


@pytest.mark.parametrize(
    ("mutator", "message"),
    (
        (lambda frames: frames[:29], "at least 30"),
        (
            lambda frames: [
                frame if index != 10 else _frame(counter=11, received_at=frame.received_at, device_id=2)
                for index, frame in enumerate(frames)
            ],
            "device_id",
        ),
        (
            lambda frames: [
                frame
                if index != 10
                else _frame(
                    counter=11,
                    received_at=frame.received_at,
                    coordinate_space="world",
                )
                for index, frame in enumerate(frames)
            ],
            "coordinate_space",
        ),
        (
            lambda frames: [
                frame
                if index != 10
                else _frame(counter=11, received_at=frames[9].received_at)
                for index, frame in enumerate(frames)
            ],
            "strictly increasing",
        ),
        (
            lambda frames: [
                frame
                if index < 10
                else _frame(counter=index + 1, received_at=1.5 + (index - 10) / 30.0)
                for index, frame in enumerate(frames)
            ],
            "150 ms",
        ),
    ),
)
def test_open_zero_rejects_invalid_capture_without_mutation(mutator, message: str) -> None:
    retargeter = SpringVrDirectRetargeter("left")
    previous = retargeter.neutral_rotations

    with pytest.raises(ValueError, match=message):
        retargeter.apply_open_zero(mutator(_open_zero_frames()))

    assert retargeter.neutral_rotations == previous


def test_reset_restores_sdk_default_reference() -> None:
    retargeter = SpringVrDirectRetargeter("left")
    retargeter.apply_open_zero(
        _open_zero_frames(rotation=_axis_angle((1.0, 0.0, 0.0), 0.4))
    )

    retargeter.reset_sdk_default()

    assert retargeter.neutral_source == "sdk_default"
    assert retargeter.neutral_rotations == (IDENTITY,) * 48
