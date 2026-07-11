"""Motion sources for official presets and L20 CSV trajectories."""

from __future__ import annotations

from dataclasses import dataclass
import csv
import json
import math
from pathlib import Path
from typing import Protocol

from .paths import data_root
from .protocol import L20Command20

CSV_FIELDS = (
    "timestamp",
    *(f"slot_{index:02d}" for index in range(20)),
    "gesture_name",
    "source",
)


@dataclass(frozen=True, slots=True)
class MotionSample:
    timestamp: float
    command: L20Command20
    gesture_name: str
    source: str


class MotionSource(Protocol):
    def reset(self) -> None: ...

    def sample(self, timestamp: float, *, loop: bool = False) -> MotionSample: ...


class StaticSource:
    def __init__(self, motion_sample: MotionSample) -> None:
        self.motion_sample = motion_sample

    def reset(self) -> None:
        return None

    def sample(self, timestamp: float, *, loop: bool = False) -> MotionSample:
        return self.motion_sample


class PresetSource:
    def __init__(self, path: Path | None = None) -> None:
        self.path = Path(path) if path is not None else data_root() / "official_presets.json"
        payload = json.loads(self.path.read_text(encoding="utf-8"))
        self.metadata: dict[str, str] = payload["metadata"]
        self._presets = {
            name: L20Command20.from_values(values)
            for name, values in payload["presets"].items()
        }

    @property
    def names(self) -> tuple[str, ...]:
        return tuple(self._presets)

    def get(self, name: str) -> L20Command20:
        try:
            return self._presets[name]
        except KeyError as exc:
            raise KeyError(f"unknown L20 preset {name!r}; available: {', '.join(self.names)}") from exc

    def motion_sample(self, name: str, timestamp: float = 0.0) -> MotionSample:
        return MotionSample(float(timestamp), self.get(name), name, "official-sdk-preset")


class CsvSource:
    def __init__(self, path: Path) -> None:
        self.path = Path(path)
        self.samples = self._read()
        self._index = 0

    def _read(self) -> tuple[MotionSample, ...]:
        samples: list[MotionSample] = []
        with self.path.open("r", encoding="utf-8-sig", newline="") as handle:
            reader = csv.DictReader(handle)
            if tuple(reader.fieldnames or ()) != CSV_FIELDS:
                raise ValueError(f"CSV header must be: {','.join(CSV_FIELDS)}")
            previous: float | None = None
            for line_number, row in enumerate(reader, start=2):
                timestamp = float(row["timestamp"])
                if not math.isfinite(timestamp):
                    raise ValueError(f"timestamp must be finite (line {line_number})")
                if timestamp < 0 or (previous is not None and timestamp <= previous):
                    raise ValueError(f"timestamps must be non-negative and strictly increasing (line {line_number})")
                command = L20Command20.from_values(
                    [float(row[f"slot_{index:02d}"]) for index in range(20)]
                )
                samples.append(
                    MotionSample(timestamp, command, row["gesture_name"], row["source"])
                )
                previous = timestamp
        if not samples:
            raise ValueError(f"CSV contains no samples: {self.path}")
        return tuple(samples)

    @property
    def duration(self) -> float:
        return self.samples[-1].timestamp

    def reset(self) -> None:
        self._index = 0

    def sample(self, timestamp: float, *, loop: bool = False) -> MotionSample:
        query = max(0.0, float(timestamp))
        if loop and self.duration > 0:
            query %= self.duration
        if query < self.samples[self._index].timestamp:
            self._index = 0
        while self._index + 1 < len(self.samples) and self.samples[self._index + 1].timestamp <= query:
            self._index += 1
        return self.samples[self._index]


def write_csv(path: Path, samples: list[MotionSample] | tuple[MotionSample, ...]) -> None:
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("w", encoding="utf-8", newline="") as handle:
        writer = csv.DictWriter(handle, fieldnames=CSV_FIELDS)
        writer.writeheader()
        for sample in samples:
            row: dict[str, object] = {
                "timestamp": f"{sample.timestamp:.9f}",
                "gesture_name": sample.gesture_name,
                "source": sample.source,
            }
            row.update(
                {f"slot_{index:02d}": f"{value:.9f}" for index, value in enumerate(sample.command.values)}
            )
            writer.writerow(row)
