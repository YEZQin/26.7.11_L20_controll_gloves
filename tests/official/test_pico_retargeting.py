from __future__ import annotations

import math

import pytest

from l20_official.pico_protocol import PICO_REQUIRED_MASK
from l20_official.pico_retargeting import PicoHandRetargeter
from l20_official.protocol import OfficialL20Mapper, SDK_URDF_JOINT_TO_SLOT

from .pico_packets import FINGER_CHAINS, anatomical_hand


def test_open_and_fist_map_all_joints_and_preserve_reserved_slots() -> None:
    open_frame = anatomical_hand("right")
    fist_frame = anatomical_hand(
        "right", curls={finger: 1.0 for finger in FINGER_CHAINS}
    )

    open_result = PicoHandRetargeter("right").map(open_frame)
    fist_result = PicoHandRetargeter("right").map(fist_frame)

    assert fist_result.finger_flexion[1] > open_result.finger_flexion[1] + 0.5
    assert fist_result.command.values[11:15] == (255.0,) * 4
    assert tuple(metric.name for metric in open_result.joints) == tuple(
        SDK_URDF_JOINT_TO_SLOT
    )
    assert len(open_result.joints) == 16


@pytest.mark.parametrize(("finger", "index"), tuple(zip(FINGER_CHAINS, range(5))))
def test_each_finger_chain_drives_its_flexion_metric(finger: str, index: int) -> None:
    open_result = PicoHandRetargeter("right").map(anatomical_hand("right"))
    curled_result = PicoHandRetargeter("right").map(
        anatomical_hand("right", curls={finger: 1.0})
    )

    assert curled_result.finger_flexion[index] > open_result.finger_flexion[index] + 0.5


def test_four_finger_side_spread_has_signed_palm_plane_lateral_motion() -> None:
    result = PicoHandRetargeter("right").map(
        anatomical_hand(
            "right",
            spread={"index": 0.35, "middle": 0.18, "ring": -0.18, "little": -0.35},
        )
    )

    assert result.lateral[1] > 0.5
    assert result.lateral[2] > 0.25
    assert result.lateral[3] < -0.25
    assert result.lateral[4] < -0.5


def test_thumb_opposition_drives_thumb_joint1() -> None:
    retargeter = PicoHandRetargeter("right")
    open_result = retargeter.map(anatomical_hand("right"))
    opposed_result = retargeter.map(anatomical_hand("right", thumb_opposition=0.8))
    mapper = OfficialL20Mapper.for_hand("right")

    open_q16 = mapper.to_q16(open_result.command)
    opposed_q16 = mapper.to_q16(opposed_result.command)
    assert opposed_q16["thumb_joint1"] > open_q16["thumb_joint1"] + 0.5
    assert opposed_result.lateral[0] > 0.5


def test_thumb_mcp_flexion_drives_joint2_without_cross_wiring_joint3() -> None:
    mapper = OfficialL20Mapper.for_hand("right")
    retargeter = PicoHandRetargeter("right")
    open_q16 = mapper.to_q16(retargeter.map(anatomical_hand("right")).command)
    mcp_q16 = mapper.to_q16(
        retargeter.map(
            anatomical_hand("right", thumb_mcp_flexion=0.6)
        ).command
    )

    joint2_delta = mcp_q16["thumb_joint2"] - open_q16["thumb_joint2"]
    joint3_delta = mcp_q16["thumb_joint3"] - open_q16["thumb_joint3"]
    assert joint2_delta > 0.4
    assert joint3_delta == pytest.approx(0.0, abs=0.01)


def test_thumb_ip_flexion_drives_joint3_without_cross_wiring_joint2() -> None:
    mapper = OfficialL20Mapper.for_hand("right")
    retargeter = PicoHandRetargeter("right")
    open_q16 = mapper.to_q16(retargeter.map(anatomical_hand("right")).command)
    ip_q16 = mapper.to_q16(
        retargeter.map(
            anatomical_hand("right", thumb_ip_flexion=0.6)
        ).command
    )

    joint2_delta = ip_q16["thumb_joint2"] - open_q16["thumb_joint2"]
    joint3_delta = ip_q16["thumb_joint3"] - open_q16["thumb_joint3"]
    assert joint3_delta > 0.4
    assert joint2_delta == pytest.approx(0.0, abs=0.01)


def test_mirrored_hands_produce_equivalent_official_commands() -> None:
    pose = {
        "curls": {"thumb": 0.7, "index": 0.9, "middle": 0.5},
        "spread": {"index": 0.20, "middle": 0.08, "ring": -0.08, "little": -0.20},
        "thumb_opposition": 0.5,
    }

    right = PicoHandRetargeter("right").map(anatomical_hand("right", **pose))
    left = PicoHandRetargeter("left").map(anatomical_hand("left", **pose))

    assert left.command.values == pytest.approx(right.command.values)
    assert left.finger_flexion == pytest.approx(right.finger_flexion)
    assert left.lateral == pytest.approx(right.lateral)


def test_mapping_is_invariant_to_translation_rotation_and_scale() -> None:
    original = anatomical_hand(
        "right",
        curls={"index": 0.9, "ring": 0.4},
        spread={"index": 0.2, "little": -0.2},
        thumb_opposition=0.45,
    )
    angle = 0.73
    cosine, sine = math.cos(angle), math.sin(angle)
    transformed_positions = tuple(
        (
            2.3 * (cosine * x - sine * z) + 4.0,
            2.3 * y - 3.0,
            2.3 * (sine * x + cosine * z) + 1.5,
        )
        for x, y, z in original.positions
    )
    transformed = anatomical_hand("right", positions=transformed_positions)

    expected = PicoHandRetargeter("right").map(original)
    actual = PicoHandRetargeter("right").map(transformed)

    assert actual.command.values == pytest.approx(expected.command.values)
    assert actual.finger_flexion == pytest.approx(expected.finger_flexion)
    assert actual.lateral == pytest.approx(expected.lateral)


def test_requested_q16_is_limited_by_official_mapper_and_reports_saturation() -> None:
    result = PicoHandRetargeter("right").map(
        anatomical_hand("right", curls={"index": 1.55})
    )
    mapper = OfficialL20Mapper.for_hand("right")
    mapped = mapper.to_q16(result.command)
    metrics = {metric.name: metric for metric in result.joints}

    for name, value in mapped.items():
        joint = mapper.model.independent_revolute[name]
        assert joint.lower is not None and joint.upper is not None
        assert joint.lower <= value <= joint.upper
    assert metrics["index_joint1"].saturated
    assert metrics["index_joint2"].saturated
    assert not metrics["index_joint1"].deadzone


def test_missing_required_joints_are_rejected_defensively() -> None:
    frame = anatomical_hand("right")
    object.__setattr__(frame, "joint_mask", PICO_REQUIRED_MASK & ~(1 << 8))

    with pytest.raises(ValueError, match="required joints"):
        PicoHandRetargeter("right").map(frame)


def test_hand_mismatch_and_untracked_frames_are_rejected() -> None:
    retargeter = PicoHandRetargeter("right")

    with pytest.raises(ValueError, match="hand"):
        retargeter.map(anatomical_hand("left"))
    with pytest.raises(ValueError, match="tracked"):
        retargeter.map(
            anatomical_hand("right", tracked=False, joint_mask=0)
        )


def test_degenerate_palm_geometry_is_rejected() -> None:
    frame = anatomical_hand("right")
    positions = list(frame.positions)
    positions[22] = positions[7]
    degenerate = anatomical_hand("right", positions=tuple(positions))

    with pytest.raises(ValueError, match="degenerate palm"):
        PicoHandRetargeter("right").map(degenerate)
