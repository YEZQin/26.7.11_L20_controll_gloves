import pytest

from l20_sim.mapping import L20Mapper
from l20_sim.model import validate_l20_model
from l20_sim.paths import urdf_path
from l20_sim.protocol import L20Command20, L20_Q16_NAMES


@pytest.mark.parametrize("hand", ["left", "right"])
def test_mapping_covers_exactly_sixteen_named_joints(hand):
    mapper = L20Mapper.for_hand(hand, validate_l20_model(urdf_path(hand)))
    q16 = mapper.to_q16(L20Command20.from_values([127.5] * 20))
    assert tuple(q16) == L20_Q16_NAMES


def test_flexion_slot_zero_maps_full_urdf_range_in_reverse():
    model = validate_l20_model(urdf_path("right"))
    mapper = L20Mapper.for_hand("right", model)
    zero = mapper.to_q16(L20Command20.from_values([0] * 20))
    full = mapper.to_q16(L20Command20.from_values([255] * 20))
    joint = model.joints["thumb_joint0"]
    assert zero["thumb_joint0"] == pytest.approx(joint.upper)
    assert full["thumb_joint0"] == pytest.approx(joint.lower)


def test_abduction_direction_differs_between_left_and_right():
    left = L20Mapper.for_hand("left", validate_l20_model(urdf_path("left")))
    right = L20Mapper.for_hand("right", validate_l20_model(urdf_path("right")))
    command = L20Command20.from_values([0] * 20)
    assert left.to_q16(command)["index_joint0"] == pytest.approx(0.26)
    assert right.to_q16(command)["index_joint0"] == pytest.approx(-0.26)


@pytest.mark.parametrize("hand", ["left", "right"])
def test_command_round_trip_is_precise(hand):
    mapper = L20Mapper.for_hand(hand, validate_l20_model(urdf_path(hand)))
    original = L20Command20.from_values([13 * i % 256 for i in range(20)], clamp=True)
    restored = mapper.to_command20(mapper.to_q16(original))
    for slot in (0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 15, 16, 17, 18, 19):
        assert restored.values[slot] == pytest.approx(original.values[slot], abs=1e-6)
    assert restored.values[11:15] == (255.0,) * 4


def test_mimics_are_expanded_from_urdf_metadata_and_clamped():
    model = validate_l20_model(urdf_path("right"))
    mapper = L20Mapper.for_hand("right", model)
    q16 = mapper.to_q16(L20Command20.from_values([0] * 20))
    q21 = mapper.expand_mimics(q16)
    assert len(q21) == 21
    assert q21["thumb_joint4"] == pytest.approx(q16["thumb_joint3"])
    assert q21["index_joint3"] == pytest.approx(
        min(model.joints["index_joint3"].upper, 1.06399 * q16["index_joint2"])
    )


def test_mapping_rejects_missing_named_joint():
    model = validate_l20_model(urdf_path("right"))
    model.joints.pop("thumb_joint0")
    with pytest.raises(ValueError, match="thumb_joint0"):
        L20Mapper.for_hand("right", model)
