from __future__ import annotations

import math

import pytest

from l20_official.protocol import (
    SDK_L20_DIRECTIONS,
    SDK_L20_MAXIMUMS,
    SDK_L20_MINIMUMS,
    OfficialCommand20,
    OfficialL20Mapper,
)


SDK_MIN = {
    "left": (0, 0, 0, 0, 0, -0.297, -0.26, -0.26, -0.26, -0.26, 0.122, 0, 0, 0, 0, 0, 0, 0, 0, 0),
    "right": (0, 0, 0, 0, 0, -0.297, -0.26, -0.26, -0.26, -0.26, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0),
}
SDK_MAX = {
    "left": (0.87, 1.4, 1.4, 1.4, 1.4, 0.683, 0.26, 0.26, 0.26, 0.26, 1.78, 0, 0, 0, 0, 1.29, 1.08, 1.08, 1.08, 1.08),
    "right": (0.87, 1.4, 1.4, 1.4, 1.4, 0.683, 0.26, 0.26, 0.26, 0.26, 1.78, 0, 0, 0, 0, 1.29, 1.08, 1.08, 1.08, 1.08),
}
SDK_DIRECTION = {
    "left": (-1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, 0, 0, 0, 0, -1, -1, -1, -1, -1),
    "right": (-1, -1, -1, -1, -1, -1, 0, 0, 0, 0, -1, 0, 0, 0, 0, -1, -1, -1, -1, -1),
}


@pytest.mark.parametrize("hand", ["left", "right"])
def test_sdk_constants_are_pinned_verbatim(hand: str) -> None:
    assert SDK_L20_MINIMUMS[hand] == SDK_MIN[hand]
    assert SDK_L20_MAXIMUMS[hand] == SDK_MAX[hand]
    assert SDK_L20_DIRECTIONS[hand] == SDK_DIRECTION[hand]


@pytest.mark.parametrize("hand", ["left", "right"])
@pytest.mark.parametrize("raw", [0.0, 127.5, 255.0])
def test_raw_to_arc_matches_sdk_formula_for_every_slot(hand: str, raw: float) -> None:
    command = OfficialCommand20.from_values([raw] * 20)
    arc = OfficialL20Mapper.for_hand(hand).to_arc20(command)
    for slot in range(20):
        if 11 <= slot <= 14:
            assert arc.values[slot] == 0.0
            continue
        low, high = SDK_MIN[hand][slot], SDK_MAX[hand][slot]
        ratio = raw / 255.0
        expected = high + ratio * (low - high) if SDK_DIRECTION[hand][slot] == -1 else low + ratio * (high - low)
        assert arc.values[slot] == pytest.approx(expected)


def test_sdk_urdf_thumb_mapping_matches_ranges_and_urdf() -> None:
    mapper = OfficialL20Mapper.for_hand("left")
    command = OfficialCommand20.from_values(range(20))
    arc = mapper.to_arc20(command)
    q16 = mapper.to_q16(command)
    assert q16["thumb_joint0"] == pytest.approx(arc.values[5])
    assert q16["thumb_joint1"] == pytest.approx(arc.values[10])
    assert q16["thumb_joint2"] == pytest.approx(arc.values[0])
    assert q16["thumb_joint3"] == pytest.approx(arc.values[15])
    assert mapper.to_q21(command)["thumb_joint4"] == pytest.approx(q16["thumb_joint3"])


def test_legacy_sim_conflict_is_reported_not_selected() -> None:
    mapper = OfficialL20Mapper.for_hand("right")
    assert mapper.profile == "sdk_urdf"
    assert mapper.conflicts[0].slots == (5, 10)


def test_command_rejects_non_finite_and_normalizes_reserved_slots() -> None:
    values = list(range(20))
    values[11:15] = [-100, 22, 999, 0]
    assert OfficialCommand20.from_values(values).values[11:15] == (255.0,) * 4
    values[0] = math.nan
    with pytest.raises(ValueError, match="finite"):
        OfficialCommand20.from_values(values)


def test_q16_round_trip_is_lossless_within_float_tolerance() -> None:
    mapper = OfficialL20Mapper.for_hand("right")
    original = OfficialCommand20.from_values([10, 20, 30, 40, 50, 60, 70, 80, 90, 100, 110, 0, 0, 0, 0, 150, 160, 170, 180, 190])
    restored = mapper.to_command20(mapper.to_q16(original))
    for slot in mapper.active_slots:
        assert restored.values[slot] == pytest.approx(original.values[slot])
