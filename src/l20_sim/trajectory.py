"""Smooth trajectory generation and command-domain safety filtering."""

from __future__ import annotations

from dataclasses import dataclass, field

from .protocol import L20Command20
from .sources import MotionSample


def minimum_jerk(start: float, end: float, alpha: float) -> float:
    t = min(1.0, max(0.0, float(alpha)))
    blend = 10.0 * t**3 - 15.0 * t**4 + 6.0 * t**5
    return float(start) + (float(end) - float(start)) * blend


def generate_trajectory(
    poses: list[tuple[str, L20Command20]],
    *,
    transition_seconds: float = 2.0,
    hz: int = 100,
    source: str = "generated-minimum-jerk",
) -> list[MotionSample]:
    if len(poses) < 2:
        raise ValueError("trajectory requires at least two poses")
    if transition_seconds <= 0 or hz <= 0:
        raise ValueError("transition_seconds and hz must be positive")
    steps = round(transition_seconds * hz)
    if steps < 1:
        raise ValueError("transition contains fewer than one sample interval")
    result = [MotionSample(0.0, poses[0][1], poses[0][0], source)]
    sample_index = 0
    for (start_name, start), (end_name, end) in zip(poses, poses[1:]):
        for step in range(1, steps + 1):
            alpha = step / steps
            values = [
                minimum_jerk(a, b, alpha)
                for a, b in zip(start.values, end.values, strict=True)
            ]
            sample_index += 1
            label = end_name if step == steps else f"{start_name}->{end_name}"
            result.append(
                MotionSample(sample_index / hz, L20Command20.from_values(values), label, source)
            )
    return result


@dataclass(slots=True)
class CommandRateLimiter:
    max_delta_per_second: float
    _previous: L20Command20 | None = field(default=None, init=False, repr=False)

    def __post_init__(self) -> None:
        if self.max_delta_per_second <= 0:
            raise ValueError("max_delta_per_second must be positive")

    def reset(self, safe_initial_command: L20Command20) -> None:
        self._previous = safe_initial_command

    def apply(self, command: L20Command20, dt: float) -> L20Command20:
        if dt <= 0:
            raise ValueError("dt must be positive")
        if self._previous is None:
            raise RuntimeError("rate limiter requires an explicit safe initial command")
        maximum = self.max_delta_per_second * dt
        values = []
        for previous, target in zip(self._previous.values, command.values, strict=True):
            delta = min(maximum, max(-maximum, target - previous))
            values.append(previous + delta)
        self._previous = L20Command20.from_values(values, clamp=True)
        return self._previous
