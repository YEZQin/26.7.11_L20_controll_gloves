"""Strict JSON Lines simulation frame recording."""

from __future__ import annotations

from dataclasses import asdict, dataclass
import json
from pathlib import Path
from typing import TextIO


@dataclass(slots=True)
class FrameRecord:
    timestamp: float
    simulation_time: float
    source: str
    gesture_name: str
    backend: str
    command20: list[float]
    q16_target: dict[str, float]
    q21_target: dict[str, float]
    q16_actual: dict[str, float]
    q21_actual: dict[str, float]
    q21_velocity: dict[str, float]
    position_error: dict[str, float]
    max_abs_velocity: float
    tracking_rms_error: float
    settled: bool
    contact_points: list[dict[str, float | int]]
    collision_count: int
    paused: bool
    emergency_stopped: bool


class FrameRecorder:
    def __init__(self, path: Path) -> None:
        self.path = Path(path)
        self._handle: TextIO | None = None

    def open(self) -> None:
        if self._handle is None:
            self.path.parent.mkdir(parents=True, exist_ok=True)
            self._handle = self.path.open("w", encoding="utf-8", newline="\n")

    def write(self, frame: FrameRecord) -> None:
        if self._handle is None:
            raise RuntimeError("recorder is not open")
        line = json.dumps(asdict(frame), ensure_ascii=False, allow_nan=False, separators=(",", ":"))
        self._handle.write(line + "\n")
        self._handle.flush()

    def close(self) -> None:
        if self._handle is not None:
            self._handle.close()
            self._handle = None

    def __enter__(self) -> "FrameRecorder":
        self.open()
        return self

    def __exit__(self, exc_type, exc, traceback) -> None:
        self.close()
