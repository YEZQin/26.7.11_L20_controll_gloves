from __future__ import annotations

import math

from .pico_frames import PicoJointMetric, PicoRetargetResult
from .pico_protocol import PICO_REQUIRED_MASK, PicoHandFrame, Position
from .protocol import OfficialCommand20, OfficialL20Mapper, SDK_URDF_JOINT_TO_SLOT


FINGER_NAMES = ("thumb", "index", "middle", "ring", "little")
FINGER_CHAINS = {
    "thumb": (2, 3, 4, 5),
    "index": (7, 8, 9, 10),
    "middle": (12, 13, 14, 15),
    "ring": (17, 18, 19, 20),
    "little": (22, 23, 24, 25),
}
FLEX_DEADZONE_RAD = 0.05
LATERAL_DEADZONE_RAD = 0.04
THUMB_OPPOSITION_SPAN_RAD = 1.20
EPSILON = 1e-9
OFFICIAL_OPEN_RAW20 = (
    255,
    255,
    255,
    255,
    255,
    255,
    10,
    100,
    180,
    240,
    245,
    255,
    255,
    255,
    255,
    255,
    255,
    255,
    255,
    255,
)

Vector = tuple[float, float, float]


class PicoHandRetargeter:
    def __init__(self, hand: str) -> None:
        if hand not in {"left", "right"}:
            raise ValueError("hand must be left or right")
        self.hand = hand
        self.mapper = OfficialL20Mapper.for_hand(hand)
        self._open_q16 = self.mapper.to_q16(
            OfficialCommand20.from_values(OFFICIAL_OPEN_RAW20)
        )

    def map(self, frame: PicoHandFrame) -> PicoRetargetResult:
        if frame.hand != self.hand:
            raise ValueError(
                f"PICO frame hand {frame.hand!r} does not match retargeter {self.hand!r}"
            )
        if not frame.tracked:
            raise ValueError("PICO position mapping requires a tracked frame")
        if frame.joint_mask & PICO_REQUIRED_MASK != PICO_REQUIRED_MASK:
            raise ValueError("PICO position mapping is missing required joints")

        forward, across, normal = self._palm_basis(frame.positions)
        requested = dict(self._open_q16)
        deadzones: dict[str, bool] = {}
        finger_flexion: list[float] = []
        lateral: list[float] = []

        thumb_chain = FINGER_CHAINS["thumb"]
        thumb_directions = self._chain_directions(frame.positions, thumb_chain)
        metacarpal = _normalize(
            _subtract(frame.positions[thumb_chain[0]], frame.positions[1]),
            "degenerate thumb metacarpal geometry",
        )
        thumb_abduction_raw = math.atan2(
            _dot(metacarpal, forward), _dot(metacarpal, across)
        )
        thumb_opposition_raw = math.atan2(
            _dot(thumb_directions[0], forward),
            _dot(thumb_directions[0], across),
        )
        thumb_proximal_raw = max(
            0.0, _out_of_plane_flexion(thumb_directions[0], forward, across, normal)
        )
        thumb_bends_raw = (
            _bend_angle(thumb_directions[0], thumb_directions[1]),
            _bend_angle(thumb_directions[1], thumb_directions[2]),
        )
        thumb_abduction, thumb_abduction_dead = _with_deadzone(
            thumb_abduction_raw, LATERAL_DEADZONE_RAD
        )
        thumb_opposition, thumb_opposition_dead = _with_deadzone(
            thumb_opposition_raw, LATERAL_DEADZONE_RAD
        )
        thumb_proximal, thumb_proximal_dead = _with_deadzone(
            thumb_proximal_raw, FLEX_DEADZONE_RAD
        )
        thumb_bends = tuple(
            _with_deadzone(value, FLEX_DEADZONE_RAD) for value in thumb_bends_raw
        )

        requested["thumb_joint0"] += thumb_abduction
        thumb_joint1 = self.mapper.model.independent_revolute["thumb_joint1"]
        assert thumb_joint1.upper is not None
        requested["thumb_joint1"] += (
            thumb_opposition
            * (thumb_joint1.upper - self._open_q16["thumb_joint1"])
            / THUMB_OPPOSITION_SPAN_RAD
        )
        requested["thumb_joint2"] += thumb_proximal
        requested["thumb_joint3"] += sum(value for value, _ in thumb_bends) / 2.0
        deadzones.update(
            {
                "thumb_joint0": thumb_abduction_dead,
                "thumb_joint1": thumb_opposition_dead,
                "thumb_joint2": thumb_proximal_dead,
                "thumb_joint3": all(deadzone for _, deadzone in thumb_bends),
            }
        )
        finger_flexion.append(
            _flexion_summary(
                thumb_proximal,
                thumb_bends[0][0],
                thumb_bends[1][0],
            )
        )
        lateral.append(
            _clamp_signed(thumb_opposition_raw / THUMB_OPPOSITION_SPAN_RAD)
        )

        q16_lateral_mirror = -1.0 if self.hand == "left" else 1.0
        for finger in FINGER_NAMES[1:]:
            directions = self._chain_directions(frame.positions, FINGER_CHAINS[finger])
            lateral_raw = math.atan2(
                _dot(directions[0], across), _dot(directions[0], forward)
            )
            proximal_raw = max(
                0.0, _out_of_plane_flexion(directions[0], forward, across, normal)
            )
            bends_raw = (
                _bend_angle(directions[0], directions[1]),
                _bend_angle(directions[1], directions[2]),
            )
            lateral_value, lateral_dead = _with_deadzone(
                lateral_raw, LATERAL_DEADZONE_RAD
            )
            proximal, proximal_dead = _with_deadzone(
                proximal_raw, FLEX_DEADZONE_RAD
            )
            bends = tuple(
                _with_deadzone(value, FLEX_DEADZONE_RAD) for value in bends_raw
            )
            requested[f"{finger}_joint0"] += q16_lateral_mirror * lateral_value
            requested[f"{finger}_joint1"] += proximal
            requested[f"{finger}_joint2"] += sum(value for value, _ in bends) / 2.0
            deadzones.update(
                {
                    f"{finger}_joint0": lateral_dead,
                    f"{finger}_joint1": proximal_dead,
                    f"{finger}_joint2": all(deadzone for _, deadzone in bends),
                }
            )
            finger_flexion.append(
                _flexion_summary(proximal, bends[0][0], bends[1][0])
            )
            lateral.append(_clamp_signed(lateral_raw / 0.50))

        command = self.mapper.to_command20(requested)
        mapped = self.mapper.to_q16(command)
        metrics: list[PicoJointMetric] = []
        for name in SDK_URDF_JOINT_TO_SLOT:
            joint = self.mapper.model.independent_revolute[name]
            assert joint.lower is not None and joint.upper is not None
            normalized = (mapped[name] - joint.lower) / (joint.upper - joint.lower)
            metrics.append(
                PicoJointMetric(
                    name=name,
                    normalized=_clamp(normalized),
                    deadzone=deadzones[name],
                    saturated=requested[name] < joint.lower
                    or requested[name] > joint.upper,
                )
            )
        return PicoRetargetResult(
            command=command,
            joints=tuple(metrics),
            finger_flexion=tuple(finger_flexion),  # type: ignore[arg-type]
            lateral=tuple(lateral),  # type: ignore[arg-type]
        )

    def _palm_basis(
        self, positions: tuple[Position, ...]
    ) -> tuple[Vector, Vector, Vector]:
        forward = _normalize(
            _subtract(positions[1], positions[0]), "degenerate palm geometry"
        )
        across_raw = _subtract(positions[7], positions[22])
        across_orthogonal = _subtract(
            across_raw, _scale(forward, _dot(across_raw, forward))
        )
        across = _normalize(across_orthogonal, "degenerate palm geometry")
        normal = _normalize(_cross(across, forward), "degenerate palm geometry")
        if self.hand == "left":
            normal = _scale(normal, -1.0)
        return forward, across, normal

    @staticmethod
    def _chain_directions(
        positions: tuple[Position, ...], chain: tuple[int, int, int, int]
    ) -> tuple[Vector, Vector, Vector]:
        return tuple(
            _normalize(
                _subtract(positions[end], positions[start]),
                "degenerate finger joint geometry",
            )
            for start, end in zip(chain, chain[1:])
        )  # type: ignore[return-value]


def _subtract(first: Position, second: Position) -> Vector:
    return tuple(a - b for a, b in zip(first, second))  # type: ignore[return-value]


def _scale(vector: Vector, amount: float) -> Vector:
    return tuple(value * amount for value in vector)  # type: ignore[return-value]


def _dot(first: Vector, second: Vector) -> float:
    return sum(a * b for a, b in zip(first, second))


def _cross(first: Vector, second: Vector) -> Vector:
    return (
        first[1] * second[2] - first[2] * second[1],
        first[2] * second[0] - first[0] * second[2],
        first[0] * second[1] - first[1] * second[0],
    )


def _normalize(vector: Vector, error: str) -> Vector:
    norm = math.sqrt(_dot(vector, vector))
    if norm <= EPSILON:
        raise ValueError(error)
    return _scale(vector, 1.0 / norm)


def _bend_angle(first: Vector, second: Vector) -> float:
    return math.acos(min(1.0, max(-1.0, _dot(first, second))))


def _out_of_plane_flexion(
    direction: Vector, forward: Vector, across: Vector, normal: Vector
) -> float:
    in_plane = math.hypot(_dot(direction, forward), _dot(direction, across))
    return math.atan2(-_dot(direction, normal), in_plane)


def _with_deadzone(value: float, threshold: float) -> tuple[float, bool]:
    if abs(value) <= threshold or math.isclose(
        abs(value), threshold, rel_tol=1e-12, abs_tol=1e-12
    ):
        return 0.0, True
    return math.copysign(abs(value) - threshold, value), False


def _flexion_summary(proximal: float, first_bend: float, second_bend: float) -> float:
    return sum(min(1.0, value / 1.40) for value in (proximal, first_bend, second_bend)) / 3.0


def _clamp(value: float) -> float:
    return min(1.0, max(0.0, value))


def _clamp_signed(value: float) -> float:
    return min(1.0, max(-1.0, value))
