from __future__ import annotations

import struct


IDENTITY = (0.0, 0.0, 0.0, 1.0)


def make_springvr_packet(
    *,
    device_id: int = 2,
    command: int = 0,
    counter: int = 7,
    local_coordinates: bool = True,
    rotations: tuple[tuple[float, float, float, float], ...] | None = None,
) -> bytes:
    values = rotations or (IDENTITY,) * 48
    packet = bytearray(1093)
    struct.pack_into(
        "<2sHBBB5s",
        packet,
        0,
        b"\x76\x51",
        1093,
        device_id,
        1,
        command,
        bytes((0, int(local_coordinates), 0, 0, 0)),
    )
    struct.pack_into("<24f", packet, 12, *([0.0] * 24))
    struct.pack_into("<53f", packet, 108, *([0.0] * 53))
    struct.pack_into(
        "<192f", packet, 320, *(component for q in values for component in q)
    )
    struct.pack_into("<I", packet, 1088, counter & 0xFFFFFFFF)
    packet[1092] = 0xFF
    return bytes(packet)
