"""L20's hardware-compatible 20-slot command representation."""

from __future__ import annotations

from dataclasses import dataclass
import math
from numbers import Real
from typing import Iterable

L20_ACTIVE_SLOTS = (0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 15, 16, 17, 18, 19)
L20_RESERVED_SLOTS = (11, 12, 13, 14)
L20_RESERVED_VALUE = 255.0
L20_JOINT_TO_SLOT = {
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
L20_Q16_NAMES = tuple(L20_JOINT_TO_SLOT)

if set(L20_JOINT_TO_SLOT.values()) != set(L20_ACTIVE_SLOTS):
    raise RuntimeError("official L20 joint map must cover exactly the 16 active slots")


class CommandValidationError(ValueError):
    """Raised when an L20 command cannot be made safe."""


@dataclass(frozen=True, slots=True)
class L20Command20:
    """Validated L20 protocol values, including normalized reserved slots."""

    values: tuple[float, ...]

    @classmethod
    def from_values(
        cls, values: Iterable[Real], *, clamp: bool = False
    ) -> "L20Command20":
        raw = tuple(values)
        if len(raw) != 20:
            raise CommandValidationError(f"L20 command requires exactly 20 values, got {len(raw)}")

        normalized: list[float] = []
        for index, value in enumerate(raw):
            if isinstance(value, bool) or not isinstance(value, Real):
                raise CommandValidationError(f"slot {index} must be a finite number")
            number = float(value)
            if not math.isfinite(number):
                raise CommandValidationError(f"slot {index} must be a finite number")
            if clamp:
                number = min(255.0, max(0.0, number))
            elif not 0.0 <= number <= 255.0:
                raise CommandValidationError(f"slot {index} must be in 0..255")
            normalized.append(number)

        for index in L20_RESERVED_SLOTS:
            normalized[index] = L20_RESERVED_VALUE
        return cls(tuple(normalized))

    @property
    def active_values(self) -> tuple[float, ...]:
        return tuple(self.values[index] for index in L20_ACTIVE_SLOTS)
