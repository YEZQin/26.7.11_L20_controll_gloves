from __future__ import annotations

from dataclasses import dataclass

from .protocol import OfficialCommand20
from .pico_protocol import SourceEndpoint


@dataclass(frozen=True, slots=True)
class PicoHealth:
    total: int
    valid: int
    rejected: int
    dropped: int
    out_of_order: int
    fps: float
    frame_age_ms: float | None
    stale: bool
    tracked: bool
    last_sequence: int | None
    last_error: str
    source: SourceEndpoint | None


@dataclass(frozen=True, slots=True)
class PicoJointMetric:
    name: str
    normalized: float
    deadzone: bool
    saturated: bool


@dataclass(frozen=True, slots=True)
class PicoRetargetResult:
    command: OfficialCommand20
    joints: tuple[PicoJointMetric, ...]
    finger_flexion: tuple[float, float, float, float, float]
    lateral: tuple[float, float, float, float, float]
