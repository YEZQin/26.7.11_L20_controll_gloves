from __future__ import annotations

from dataclasses import dataclass
import math
import struct


PICO_MAGIC = b"L20PICO\x00"
PICO_VERSION = 1
PICO_JOINT_COUNT = 26
PICO_PACKET = struct.Struct("<8sBBHIQI78f")
PICO_PACKET_SIZE = PICO_PACKET.size
PICO_DISCOVER = b"L20_DISCOVER_V1"
PICO_READY = b"L20_READY_V1"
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
PICO_REQUIRED_MASK = sum(1 << index for index in REQUIRED_JOINT_INDICES)
_PICO_ALL_JOINTS_MASK = (1 << PICO_JOINT_COUNT) - 1
_HAND_TO_CODE = {"left": 0, "right": 1}
_CODE_TO_HAND = {value: key for key, value in _HAND_TO_CODE.items()}

Position = tuple[float, float, float]
SourceEndpoint = tuple[str, int]


def _validate_uint(value: object, name: str, maximum: int) -> int:
    if isinstance(value, bool) or not isinstance(value, int) or not 0 <= value <= maximum:
        raise ValueError(f"{name} must be an integer in 0..{maximum}")
    return value


@dataclass(frozen=True, slots=True)
class PicoHandFrame:
    sequence: int
    hand: str
    tracked: bool
    source_time_us: int
    joint_mask: int
    positions: tuple[Position, ...]
    received_at: float
    source: SourceEndpoint

    def __post_init__(self) -> None:
        _validate_uint(self.sequence, "sequence", 0xFFFFFFFF)
        if self.hand not in _HAND_TO_CODE:
            raise ValueError("hand must be left or right")
        if not isinstance(self.tracked, bool):
            raise ValueError("tracked must be a bool")
        _validate_uint(self.source_time_us, "source_time_us", 0xFFFFFFFFFFFFFFFF)
        mask = _validate_uint(self.joint_mask, "joint_mask", _PICO_ALL_JOINTS_MASK)
        if self.tracked:
            if mask == 0:
                raise ValueError("tracked frame joint mask must not be empty")
            if mask & PICO_REQUIRED_MASK != PICO_REQUIRED_MASK:
                raise ValueError("tracked frame joint mask is missing required joints")

        try:
            positions = tuple(
                tuple(float(value) for value in position) for position in self.positions
            )
        except (TypeError, ValueError) as error:
            raise ValueError("positions must contain numeric triples") from error
        if len(positions) != PICO_JOINT_COUNT or any(len(position) != 3 for position in positions):
            raise ValueError(f"positions must contain {PICO_JOINT_COUNT} triples")
        if not all(math.isfinite(value) for position in positions for value in position):
            raise ValueError("positions must be finite")
        object.__setattr__(self, "positions", positions)

        try:
            received_at = float(self.received_at)
        except (TypeError, ValueError) as error:
            raise ValueError("received_at must be finite") from error
        if not math.isfinite(received_at):
            raise ValueError("received_at must be finite")
        object.__setattr__(self, "received_at", received_at)

        if (
            not isinstance(self.source, tuple)
            or len(self.source) != 2
            or not isinstance(self.source[0], str)
        ):
            raise ValueError("source must be a host and port tuple")
        _validate_uint(self.source[1], "source port", 65535)


def encode_pico_packet(frame: PicoHandFrame) -> bytes:
    """Encode a frame using the fixed-size PICO wire protocol."""
    if not isinstance(frame, PicoHandFrame):
        raise TypeError("frame must be a PicoHandFrame")
    position_values = tuple(value for position in frame.positions for value in position)
    return PICO_PACKET.pack(
        PICO_MAGIC,
        PICO_VERSION,
        _HAND_TO_CODE[frame.hand],
        1 if frame.tracked else 0,
        frame.sequence,
        frame.source_time_us,
        frame.joint_mask,
        *position_values,
    )


def decode_pico_packet(
    data: bytes, *, received_at: float, source: SourceEndpoint
) -> PicoHandFrame:
    """Decode and validate one exact-size PICO hand-pose datagram."""
    if len(data) != PICO_PACKET_SIZE:
        raise ValueError(f"PICO packet length must be {PICO_PACKET_SIZE}")
    magic, version, hand_code, tracked_code, sequence, source_time_us, joint_mask, *values = (
        PICO_PACKET.unpack(data)
    )
    if magic != PICO_MAGIC:
        raise ValueError("PICO packet magic is invalid")
    if version != PICO_VERSION:
        raise ValueError("PICO packet version is invalid")
    if hand_code not in _CODE_TO_HAND:
        raise ValueError("PICO packet hand is invalid")
    if tracked_code not in (0, 1):
        raise ValueError("PICO packet tracking flag is invalid")
    positions = tuple(
        (values[index], values[index + 1], values[index + 2])
        for index in range(0, len(values), 3)
    )
    return PicoHandFrame(
        sequence=sequence,
        hand=_CODE_TO_HAND[hand_code],
        tracked=bool(tracked_code),
        source_time_us=source_time_us,
        joint_mask=joint_mask,
        positions=positions,
        received_at=received_at,
        source=source,
    )
