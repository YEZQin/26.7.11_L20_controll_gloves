from __future__ import annotations

import math

from l20_official.pico_protocol import PicoHandFrame


ALL_JOINTS_MASK = (1 << 26) - 1


def make_pico_frame(**changes: object) -> PicoHandFrame:
    values: dict[str, object] = {
        "sequence": 1,
        "hand": "right",
        "tracked": True,
        "source_time_us": 1_000_000,
        "joint_mask": ALL_JOINTS_MASK,
        "positions": ((0.0, 0.0, 0.0),) * 26,
        "received_at": 1.0,
        "source": ("10.0.0.8", 53120),
    }
    values.update(changes)
    return PicoHandFrame(**values)  # type: ignore[arg-type]


FINGER_CHAINS = {
    "thumb": (2, 3, 4, 5),
    "index": (7, 8, 9, 10),
    "middle": (12, 13, 14, 15),
    "ring": (17, 18, 19, 20),
    "little": (22, 23, 24, 25),
}


def anatomical_hand(
    hand: str = "right",
    *,
    curls: dict[str, float] | None = None,
    spread: dict[str, float] | None = None,
    thumb_opposition: float = 0.0,
    thumb_mcp_flexion: float = 0.0,
    thumb_ip_flexion: float = 0.0,
    **changes: object,
) -> PicoHandFrame:
    if hand not in {"left", "right"}:
        raise ValueError("hand must be left or right")
    positions = [(0.0, 0.0, 0.0) for _ in range(26)]
    positions[0] = (0.0, -0.45, 0.0)  # Wrist
    positions[1] = (0.0, 0.0, 0.0)  # Palm

    bases = {"index": 0.30, "middle": 0.10, "ring": -0.10, "little": -0.30}
    lengths = (0.30, 0.25, 0.20)
    for metacarpal, (finger, chain) in zip((6, 11, 16, 21), tuple(FINGER_CHAINS.items())[1:]):
        x = bases[finger]
        positions[metacarpal] = (x * 0.5, 0.12, 0.0)
        positions[chain[0]] = (x, 0.25, 0.0)
        angle = (spread or {}).get(finger, 0.0)
        curl = (curls or {}).get(finger, 0.0)
        current = positions[chain[0]]
        for segment, (joint, length) in enumerate(zip(chain[1:], lengths), 1):
            theta = curl * segment
            direction = (
                math.sin(angle) * math.cos(theta),
                math.cos(angle) * math.cos(theta),
                -math.sin(theta),
            )
            current = tuple(current[index] + length * direction[index] for index in range(3))
            positions[joint] = current

    thumb_chain = FINGER_CHAINS["thumb"]
    positions[thumb_chain[0]] = (0.22, 0.0, 0.0)
    thumb_curl = (curls or {}).get("thumb", 0.0)
    current = positions[thumb_chain[0]]
    for segment, (joint, length) in enumerate(zip(thumb_chain[1:], (0.24, 0.20, 0.16)), 1):
        theta = thumb_curl * segment
        if segment >= 2:
            theta += thumb_mcp_flexion
        if segment >= 3:
            theta += thumb_ip_flexion
        direction = (
            math.cos(thumb_opposition) * math.cos(theta),
            math.sin(thumb_opposition) * math.cos(theta),
            -math.sin(theta),
        )
        current = tuple(current[index] + length * direction[index] for index in range(3))
        positions[joint] = current

    if hand == "left":
        positions = [(-x, y, z) for x, y, z in positions]
    changes.setdefault("positions", tuple(positions))
    return make_pico_frame(hand=hand, **changes)
