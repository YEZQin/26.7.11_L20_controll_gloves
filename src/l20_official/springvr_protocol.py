from __future__ import annotations

from dataclasses import dataclass
import math
import struct


FRAME_SIZE = 1093
ROTATION_OFFSET = 320
Quaternion = tuple[float, float, float, float]
BONE_NAMES = (
    "root",
    "hips",
    "right_thigh",
    "right_calf",
    "right_foot",
    "left_thigh",
    "left_calf",
    "left_foot",
    "chest",
    "neck",
    "right_shoulder",
    "right_upper_arm",
    "right_lower_arm",
    "right_hand",
    "left_shoulder",
    "left_upper_arm",
    "left_lower_arm",
    "left_hand",
    "right_thumb_proximal",
    "right_thumb_intermediate",
    "right_thumb_distal",
    "right_index_proximal",
    "right_index_intermediate",
    "right_index_distal",
    "right_middle_proximal",
    "right_middle_intermediate",
    "right_middle_distal",
    "right_ring_proximal",
    "right_ring_intermediate",
    "right_ring_distal",
    "right_little_proximal",
    "right_little_intermediate",
    "right_little_distal",
    "left_thumb_proximal",
    "left_thumb_intermediate",
    "left_thumb_distal",
    "left_index_proximal",
    "left_index_intermediate",
    "left_index_distal",
    "left_middle_proximal",
    "left_middle_intermediate",
    "left_middle_distal",
    "left_ring_proximal",
    "left_ring_intermediate",
    "left_ring_distal",
    "left_little_proximal",
    "left_little_intermediate",
    "left_little_distal",
)


@dataclass(frozen=True, slots=True)
class SpringVrFrame:
    received_at: float
    device_id: int
    id_quantity: int
    command: int
    coordinate_space: str
    positions: tuple[tuple[float, float, float], ...]
    blendshapes: tuple[float, ...]
    rotations: tuple[Quaternion, ...]
    counter: int
    raw_rotation_norms: tuple[float, ...] = ()


def _quaternion(values: tuple[float, ...], index: int) -> Quaternion:
    q = tuple(float(v) for v in values[index * 4 : index * 4 + 4])
    if not all(math.isfinite(v) for v in q):
        raise ValueError(f"bone {index} quaternion must be finite")
    norm = math.sqrt(sum(v * v for v in q))
    if norm < 0.5 or norm > 1.5:
        raise ValueError(f"bone {index} quaternion norm is invalid")
    return tuple(v / norm for v in q)


def hand_bone_indices(hand: str) -> tuple[int, ...]:
    if hand == "right":
        return (13,) + tuple(range(18, 33))
    if hand == "left":
        return (17,) + tuple(range(33, 48))
    raise ValueError("hand must be left or right")


def decode_springvr_datagram(payload: bytes, *, received_at: float) -> SpringVrFrame:
    if len(payload) != FRAME_SIZE:
        raise ValueError("SpringVR frame length must be 1093")
    if payload[:2] != b"\x76\x51":
        raise ValueError("SpringVR frame header is invalid")
    if struct.unpack_from("<H", payload, 2)[0] != FRAME_SIZE:
        raise ValueError("SpringVR declared length is invalid")
    if payload[-1] != 0xFF:
        raise ValueError("SpringVR frame tail is invalid")
    device_id = payload[4]
    if not 1 <= device_id <= 12:
        raise ValueError("SpringVR device id must be 1..12")
    coordinate_flag = payload[8]
    if coordinate_flag not in (0, 1):
        raise ValueError("SpringVR coordinate-space flag must be 0 or 1")
    position_values = struct.unpack_from("<24f", payload, 12)
    blendshapes = tuple(float(v) for v in struct.unpack_from("<53f", payload, 108))
    rotation_values = struct.unpack_from("<192f", payload, ROTATION_OFFSET)
    if not all(math.isfinite(v) for v in position_values + tuple(blendshapes)):
        raise ValueError("SpringVR numeric fields must be finite")
    positions = tuple(
        tuple(float(v) for v in position_values[i : i + 3])
        for i in range(0, 24, 3)
    )
    raw_rotation_norms = tuple(
        math.sqrt(sum(value * value for value in rotation_values[i * 4 : i * 4 + 4]))
        for i in range(48)
    )
    rotations = tuple(_quaternion(rotation_values, i) for i in range(48))
    return SpringVrFrame(
        float(received_at),
        device_id,
        payload[5],
        payload[6],
        "local" if coordinate_flag == 1 else "world",
        positions,
        blendshapes,
        rotations,
        struct.unpack_from("<I", payload, 1088)[0],
        raw_rotation_norms,
    )
