"""Wall-clock timing helpers for deterministic real-time control pacing."""

from __future__ import annotations

import math
from typing import Callable


def bounded_elapsed(
    previous: float,
    current: float,
    *,
    minimum: float,
    maximum: float = 0.020,
) -> float:
    """Return elapsed wall time bounded for stable rate limiting."""

    values = (float(previous), float(current), float(minimum), float(maximum))
    if not all(math.isfinite(value) for value in values):
        raise ValueError("timing values must be finite")
    if minimum <= 0.0:
        raise ValueError("minimum must be positive")
    if maximum < minimum:
        raise ValueError("maximum must be at least minimum")
    return min(maximum, max(minimum, current - previous))


class DeadlinePacer:
    """Pace a loop to absolute deadlines without accumulating work time."""

    def __init__(
        self,
        period: float,
        *,
        clock: Callable[[], float],
        sleep: Callable[[float], None],
    ) -> None:
        selected = float(period)
        if not math.isfinite(selected) or selected <= 0.0:
            raise ValueError("period must be a finite positive value")
        self.period = selected
        self._clock = clock
        self._sleep = sleep
        self._deadline: float | None = None

    @property
    def deadline(self) -> float | None:
        return self._deadline

    def reset(self) -> None:
        self._deadline = float(self._clock()) + self.period

    def wait(self) -> None:
        if self._deadline is None:
            self.reset()
            return
        now = float(self._clock())
        remaining = self._deadline - now
        if remaining > 0.0:
            self._sleep(remaining)
        now = float(self._clock())
        if now - self._deadline >= self.period * 5.0:
            self._deadline = now + self.period
        else:
            self._deadline += self.period

