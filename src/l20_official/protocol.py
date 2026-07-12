"""SDK-compatible L20 raw, arc and official-URDF conversions."""

from __future__ import annotations

from dataclasses import dataclass
import math
from numbers import Real
from typing import Iterable, Mapping

from l20_sim.model import UrdfModel, validate_l20_model
from l20_sim.paths import urdf_path


ACTIVE_SLOTS = (0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 15, 16, 17, 18, 19)
RESERVED_SLOTS = (11, 12, 13, 14)

SDK_L20_MINIMUMS = {
    "left": (0, 0, 0, 0, 0, -0.297, -0.26, -0.26, -0.26, -0.26, 0.122, 0, 0, 0, 0, 0, 0, 0, 0, 0),
    "right": (0, 0, 0, 0, 0, -0.297, -0.26, -0.26, -0.26, -0.26, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0),
}
SDK_L20_MAXIMUMS = {
    "left": (0.87, 1.4, 1.4, 1.4, 1.4, 0.683, 0.26, 0.26, 0.26, 0.26, 1.78, 0, 0, 0, 0, 1.29, 1.08, 1.08, 1.08, 1.08),
    "right": (0.87, 1.4, 1.4, 1.4, 1.4, 0.683, 0.26, 0.26, 0.26, 0.26, 1.78, 0, 0, 0, 0, 1.29, 1.08, 1.08, 1.08, 1.08),
}
SDK_L20_DIRECTIONS = {
    "left": (-1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, 0, 0, 0, 0, -1, -1, -1, -1, -1),
    "right": (-1, -1, -1, -1, -1, -1, 0, 0, 0, 0, -1, 0, 0, 0, 0, -1, -1, -1, -1, -1),
}

SDK_URDF_JOINT_TO_SLOT = {
    "thumb_joint0": 5,
    "thumb_joint1": 10,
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


@dataclass(frozen=True, slots=True)
class OfficialCommand20:
    values: tuple[float, ...]

    @classmethod
    def from_values(cls, values: Iterable[Real]) -> "OfficialCommand20":
        raw = tuple(values)
        if len(raw) != 20:
            raise ValueError(f"official L20 command requires 20 values, got {len(raw)}")
        normalized: list[float] = []
        for slot, value in enumerate(raw):
            if isinstance(value, bool) or not isinstance(value, Real):
                raise ValueError(f"slot {slot} must be a finite number")
            number = float(value)
            if not math.isfinite(number):
                raise ValueError(f"slot {slot} must be a finite number")
            normalized.append(min(255.0, max(0.0, number)))
        for slot in RESERVED_SLOTS:
            normalized[slot] = 255.0
        return cls(tuple(normalized))


@dataclass(frozen=True, slots=True)
class OfficialArc20:
    values: tuple[float, ...]


@dataclass(frozen=True, slots=True)
class MappingConflict:
    slots: tuple[int, ...]
    official_profile: str
    conflicting_profile: str
    description: str


@dataclass(frozen=True, slots=True)
class OfficialL20Mapper:
    hand: str
    model: UrdfModel
    profile: str = "sdk_urdf"
    conflicts: tuple[MappingConflict, ...] = (
        MappingConflict(
            slots=(5, 10),
            official_profile="sdk_urdf",
            conflicting_profile="legacy_sim",
            description="thumb slots 5/10 differ in legacy_sim",
        ),
    )

    @classmethod
    def for_hand(cls, hand: str) -> "OfficialL20Mapper":
        if hand not in {"left", "right"}:
            raise ValueError(f"hand must be left or right, got {hand!r}")
        model = validate_l20_model(urdf_path(hand))
        for name, slot in SDK_URDF_JOINT_TO_SLOT.items():
            joint = model.independent_revolute[name]
            low, high = SDK_L20_MINIMUMS[hand][slot], SDK_L20_MAXIMUMS[hand][slot]
            if joint.lower is None or joint.upper is None:
                raise ValueError(f"joint {name} lacks URDF limits")
            if not math.isclose(joint.lower, low, abs_tol=1e-9) or not math.isclose(joint.upper, high, abs_tol=1e-9):
                raise ValueError(f"SDK arc range for slot {slot} differs from URDF joint {name}")
        return cls(hand=hand, model=model)

    @property
    def active_slots(self) -> tuple[int, ...]:
        return ACTIVE_SLOTS

    def to_arc20(self, command: OfficialCommand20) -> OfficialArc20:
        minimums = SDK_L20_MINIMUMS[self.hand]
        maximums = SDK_L20_MAXIMUMS[self.hand]
        directions = SDK_L20_DIRECTIONS[self.hand]
        values: list[float] = []
        for slot, raw in enumerate(command.values):
            if slot in RESERVED_SLOTS:
                values.append(0.0)
                continue
            ratio = raw / 255.0
            low, high = minimums[slot], maximums[slot]
            values.append(high + ratio * (low - high) if directions[slot] == -1 else low + ratio * (high - low))
        return OfficialArc20(tuple(values))

    def to_q16(self, command: OfficialCommand20) -> dict[str, float]:
        arc = self.to_arc20(command)
        return {name: arc.values[slot] for name, slot in SDK_URDF_JOINT_TO_SLOT.items()}

    def to_q21(self, command: OfficialCommand20) -> dict[str, float]:
        q16 = self.to_q16(command)
        targets: dict[str, float] = {}
        for name, joint in self.model.revolute.items():
            if joint.mimic is None:
                value = q16[name]
            else:
                value = joint.mimic.multiplier * q16[joint.mimic.source] + joint.mimic.offset
            assert joint.lower is not None and joint.upper is not None
            targets[name] = min(joint.upper, max(joint.lower, value))
        return targets

    def to_command20(self, q16: Mapping[str, Real]) -> OfficialCommand20:
        missing = set(SDK_URDF_JOINT_TO_SLOT) - set(q16)
        if missing:
            raise ValueError("q16 is missing joints: " + ", ".join(sorted(missing)))
        minimums = SDK_L20_MINIMUMS[self.hand]
        maximums = SDK_L20_MAXIMUMS[self.hand]
        directions = SDK_L20_DIRECTIONS[self.hand]
        values = [255.0] * 20
        for name, slot in SDK_URDF_JOINT_TO_SLOT.items():
            low, high = minimums[slot], maximums[slot]
            value = min(high, max(low, float(q16[name])))
            ratio = (value - low) / (high - low)
            if directions[slot] == -1:
                ratio = 1.0 - ratio
            values[slot] = ratio * 255.0
        return OfficialCommand20.from_values(values)
