import math

import pytest

from l20_official.pico_protocol import (
    PICO_JOINT_COUNT,
    PICO_MAGIC,
    PICO_PACKET_SIZE,
    PicoHandFrame,
    decode_pico_packet,
    encode_pico_packet,
)


REQUIRED_JOINT_INDICES = (
    0,
    1,
    2,
    3,
    4,
    5,
    7,
    8,
    9,
    10,
    12,
    13,
    14,
    15,
    17,
    18,
    19,
    20,
    22,
    23,
    24,
    25,
)


def make_positions() -> tuple[tuple[float, float, float], ...]:
    return tuple((float(index), float(index) + 0.25, -float(index)) for index in range(26))


def make_frame(**changes: object) -> PicoHandFrame:
    values: dict[str, object] = {
        "sequence": 7,
        "hand": "right",
        "tracked": True,
        "source_time_us": 123_456,
        "joint_mask": (1 << 26) - 1,
        "positions": make_positions(),
        "received_at": 4.5,
        "source": ("10.0.0.8", 53120),
    }
    values.update(changes)
    return PicoHandFrame(**values)  # type: ignore[arg-type]


def test_packet_round_trip_uses_documented_340_byte_layout() -> None:
    frame = make_frame()

    payload = encode_pico_packet(frame)
    decoded = decode_pico_packet(payload, received_at=9.0, source=frame.source)

    assert PICO_JOINT_COUNT == 26
    assert PICO_PACKET_SIZE == 340
    assert len(payload) == 340
    assert decoded.sequence == 7
    assert decoded.hand == "right"
    assert decoded.tracked is True
    assert decoded.source_time_us == 123_456
    assert decoded.joint_mask == (1 << 26) - 1
    assert decoded.positions == frame.positions
    assert decoded.received_at == 9.0
    assert decoded.source == frame.source


def test_magic_is_the_exact_nul_terminated_wire_literal() -> None:
    assert PICO_MAGIC == b"L20PICO\x00"


@pytest.mark.parametrize("size", [PICO_PACKET_SIZE - 1, PICO_PACKET_SIZE + 1])
def test_decoder_rejects_short_or_long_packets(size: int) -> None:
    with pytest.raises(ValueError, match="length"):
        decode_pico_packet(bytes(size), received_at=0.0, source=("127.0.0.1", 1))


@pytest.mark.parametrize("offset,value", [(0, 0), (8, 2), (9, 2)])
def test_decoder_rejects_wrong_magic_version_or_hand(offset: int, value: int) -> None:
    packet = bytearray(encode_pico_packet(make_frame()))
    packet[offset] = value

    with pytest.raises(ValueError):
        decode_pico_packet(bytes(packet), received_at=0.0, source=("127.0.0.1", 1))


@pytest.mark.parametrize("value", [math.nan, math.inf, -math.inf])
def test_frame_rejects_nonfinite_position_values(value: float) -> None:
    positions = list(make_positions())
    positions[0] = (value, 0.0, 0.0)

    with pytest.raises(ValueError, match="finite"):
        make_frame(positions=positions)


def test_tracked_frame_requires_a_nonempty_mask_with_required_joints() -> None:
    with pytest.raises(ValueError, match="mask"):
        make_frame(joint_mask=0)

    missing_required = ((1 << 26) - 1) & ~(1 << REQUIRED_JOINT_INDICES[0])
    with pytest.raises(ValueError, match="required"):
        make_frame(joint_mask=missing_required)


def test_untracked_frame_can_explicitly_send_a_zero_mask() -> None:
    frame = make_frame(tracked=False, joint_mask=0)

    decoded = decode_pico_packet(
        encode_pico_packet(frame), received_at=6.5, source=frame.source
    )

    assert decoded.tracked is False
    assert decoded.joint_mask == 0


def test_frame_is_immutable_and_copies_positions_to_nested_tuples() -> None:
    source_positions = [[0.0, 1.0, 2.0] for _ in range(26)]
    frame = make_frame(positions=source_positions)
    source_positions[0][0] = 99.0

    assert frame.positions[0] == (0.0, 1.0, 2.0)
    with pytest.raises(AttributeError):
        frame.sequence = 8  # type: ignore[misc]
