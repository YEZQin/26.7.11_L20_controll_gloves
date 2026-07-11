import math

import pytest

from l20_sim.protocol import (
    L20_ACTIVE_SLOTS,
    L20_Q16_NAMES,
    CommandValidationError,
    L20Command20,
)


def test_protocol_schema_matches_l20_active_slots():
    assert L20_ACTIVE_SLOTS == (0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 15, 16, 17, 18, 19)
    assert L20_Q16_NAMES == (
        "thumb_joint0",
        "index_joint1",
        "middle_joint1",
        "ring_joint1",
        "little_joint1",
        "thumb_joint1",
        "index_joint0",
        "middle_joint0",
        "ring_joint0",
        "little_joint0",
        "thumb_joint2",
        "thumb_joint3",
        "index_joint2",
        "middle_joint2",
        "ring_joint2",
        "little_joint2",
    )


def test_command_requires_exactly_twenty_values():
    with pytest.raises(CommandValidationError, match="exactly 20"):
        L20Command20.from_values([0] * 19)


@pytest.mark.parametrize("bad", [math.nan, math.inf, -math.inf, True, "12"])
def test_command_rejects_non_finite_or_non_numeric_values(bad):
    values = [0.0] * 20
    values[3] = bad
    with pytest.raises(CommandValidationError, match="slot 3"):
        L20Command20.from_values(values)


def test_command_rejects_out_of_range_without_clamping():
    values = [0.0] * 20
    values[7] = 256
    with pytest.raises(CommandValidationError, match="0..255"):
        L20Command20.from_values(values)


def test_command_clamps_and_normalizes_reserved_slots():
    values = [-1.0, 300.0] + [12.0] * 18
    command = L20Command20.from_values(values, clamp=True)
    assert command.values[0:2] == (0.0, 255.0)
    assert command.values[11:15] == (255.0, 255.0, 255.0, 255.0)
    assert len(command.active_values) == 16


def test_values_are_immutable():
    command = L20Command20.from_values([0.0] * 20)
    assert isinstance(command.values, tuple)
