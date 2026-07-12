"""Conversions between L20 protocol slots and named URDF joints."""

from __future__ import annotations

from dataclasses import dataclass
import json

from .model import UrdfModel
from .paths import project_root
from .protocol import L20_JOINT_TO_SLOT, L20_Q16_NAMES, L20Command20


def _clamp(value: float, lower: float, upper: float) -> float:
    return min(upper, max(lower, value))


@dataclass(frozen=True, slots=True)
class L20Mapper:
    hand: str
    model: UrdfModel
    directions: tuple[int, ...]

    @classmethod
    def for_hand(cls, hand: str, model: UrdfModel) -> "L20Mapper":
        if hand not in {"left", "right"}:
            raise ValueError(f"hand must be left or right, got {hand!r}")
        config_path = project_root() / "config" / "l20_mapping.json"
        config = json.loads(config_path.read_text(encoding="utf-8"))
        directions = tuple(int(value) for value in config["directions"][hand])
        if len(directions) != 20:
            raise ValueError(f"mapping for {hand} must contain 20 directions")
        if config.get("joint_to_slot") != L20_JOINT_TO_SLOT:
            raise ValueError("configured L20 joint map does not match the pinned official map")
        for name in L20_Q16_NAMES:
            joint = model.independent_revolute.get(name)
            if joint is None:
                raise ValueError(f"model is missing independent L20 joint {name}")
            if joint.lower is None or joint.upper is None or joint.lower >= joint.upper:
                raise ValueError(f"joint {name} has invalid limits")
        return cls(hand, model, directions)

    def to_q16(self, command: L20Command20) -> dict[str, float]:
        targets: dict[str, float] = {}
        for name, slot in L20_JOINT_TO_SLOT.items():
            joint = self.model.joints[name]
            assert joint.lower is not None and joint.upper is not None
            ratio = command.values[slot] / 255.0
            if self.directions[slot] < 0:
                ratio = 1.0 - ratio
            targets[name] = joint.lower + ratio * (joint.upper - joint.lower)
        return targets

    def to_command20(self, q16: dict[str, float]) -> L20Command20:
        values = [255.0] * 20
        for name, slot in L20_JOINT_TO_SLOT.items():
            if name not in q16:
                raise ValueError(f"q16 is missing joint {name}")
            joint = self.model.joints[name]
            assert joint.lower is not None and joint.upper is not None
            angle = _clamp(float(q16[name]), joint.lower, joint.upper)
            ratio = (angle - joint.lower) / (joint.upper - joint.lower)
            if self.directions[slot] < 0:
                ratio = 1.0 - ratio
            values[slot] = ratio * 255.0
        return L20Command20.from_values(values)

    def expand_mimics(self, q16: dict[str, float]) -> dict[str, float]:
        missing = set(self.model.independent_revolute) - set(q16)
        if missing:
            raise ValueError("q16 is missing joints: " + ", ".join(sorted(missing)))
        targets: dict[str, float] = {}
        for name, joint in self.model.revolute.items():
            if joint.mimic is None:
                value = float(q16[name])
            else:
                if joint.mimic.source not in q16:
                    raise ValueError(f"mimic source missing from q16: {joint.mimic.source}")
                value = (
                    joint.mimic.multiplier * float(q16[joint.mimic.source])
                    + joint.mimic.offset
                )
            if joint.lower is not None and joint.upper is not None:
                value = _clamp(value, joint.lower, joint.upper)
            targets[name] = value
        return targets
