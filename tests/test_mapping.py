import pytest

from l20_sim.mapping import L20Mapper
from l20_sim.model import validate_l20_model
from l20_sim.paths import urdf_path
from l20_sim.protocol import L20Command20, L20_JOINT_TO_SLOT, L20_Q16_NAMES


OFFICIAL_JOINT_TO_SLOT = {
    "thumb_joint0": 10,
    "thumb_joint1": 5,
    "thumb_joint2": 0,
    "thumb_joint3": 15,
    "index_joint0": 6,
    "index_joint1": 1,
    "index_joint2": 16,
    "middle_joint0": 7,
    "middle_joint1": 2,
    "middle_joint2": 17,
    "ring_joint0": 8,
    "ring_joint1": 3,
    "ring_joint2": 18,
    "little_joint0": 9,
    "little_joint1": 4,
    "little_joint2": 19,
}


@pytest.mark.parametrize("hand", ["left", "right"])
def test_mapping_covers_exactly_sixteen_named_joints(hand):
    mapper = L20Mapper.for_hand(hand, validate_l20_model(urdf_path(hand)))
    q16 = mapper.to_q16(L20Command20.from_values([127.5] * 20))
    assert tuple(q16) == L20_Q16_NAMES


def test_official_joint_to_slot_table_is_exact():
    assert L20_JOINT_TO_SLOT == OFFICIAL_JOINT_TO_SLOT


def test_slot_zero_maps_thumb_base_flexion_joint_in_reverse():
    model = validate_l20_model(urdf_path("right"))
    mapper = L20Mapper.for_hand("right", model)
    zero = mapper.to_q16(L20Command20.from_values([0] * 20))
    full = mapper.to_q16(L20Command20.from_values([255] * 20))
    joint = model.joints["thumb_joint2"]
    assert zero["thumb_joint2"] == pytest.approx(joint.upper)
    assert full["thumb_joint2"] == pytest.approx(joint.lower)


@pytest.mark.parametrize("hand", ["left", "right"])
def test_q16_uses_official_l20_joint_map(hand):
    model = validate_l20_model(urdf_path(hand))
    mapper = L20Mapper.for_hand(hand, model)
    command = L20Command20.from_values([float(index * 11) for index in range(20)])
    q16 = mapper.to_q16(command)
    for name, slot in OFFICIAL_JOINT_TO_SLOT.items():
        joint = model.revolute[name]
        ratio = command.values[slot] / 255.0
        if mapper.directions[slot] < 0:
            ratio = 1.0 - ratio
        expected = joint.lower + ratio * (joint.upper - joint.lower)
        assert q16[name] == pytest.approx(expected)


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
