"""Official five-fingertip tactile frames, replay and simulated contact projection."""

from __future__ import annotations

from dataclasses import dataclass
from enum import Enum
import json
import math
from pathlib import Path
from typing import Iterator, Mapping, Sequence

import numpy as np


FINGERS = ("thumb", "index", "middle", "ring", "little")


class PalmStatus(str, Enum):
    UNAVAILABLE = "unavailable"
    AVAILABLE = "available"


@dataclass(frozen=True, slots=True)
class TactileSummary:
    mass: float
    peak: float
    peak_row: int
    peak_col: int
    units: str


@dataclass(frozen=True, slots=True)
class TactileFrame:
    timestamp: float
    hand: str
    source: str
    matrices: Mapping[str, np.ndarray]
    summary: Mapping[str, TactileSummary]
    palm_matrix: np.ndarray | None
    palm_status: PalmStatus


@dataclass(frozen=True, slots=True)
class ContactSample:
    finger: str
    local_u: float
    local_v: float
    normal_force: float


def validate_matrix(value: object, *, shape: tuple[int, int] = (12, 6)) -> np.ndarray:
    matrix = np.asarray(value, dtype=np.float32)
    if matrix.shape != shape or not np.isfinite(matrix).all():
        raise ValueError(f"L20 tactile matrix must be finite with shape {shape}")
    matrix = np.array(matrix, copy=True)
    matrix.setflags(write=False)
    return matrix


def display_matrix(matrix: np.ndarray) -> np.ndarray:
    return np.flipud(matrix)


def _summarize(matrix: np.ndarray, units: str) -> TactileSummary:
    row, col = np.unravel_index(int(np.argmax(matrix)), matrix.shape)
    return TactileSummary(float(matrix.sum()), float(matrix[row, col]), int(row), int(col), units)


def _frame(
    matrices: Mapping[str, object],
    *,
    hand: str,
    timestamp: float,
    source: str,
    units: str,
    palm_matrix: object | None = None,
) -> TactileFrame:
    if hand not in {"left", "right"}:
        raise ValueError("hand must be left or right")
    if not math.isfinite(float(timestamp)):
        raise ValueError("tactile timestamp must be finite")
    parsed = {finger: validate_matrix(matrices[finger]) for finger in FINGERS}
    palm = None if palm_matrix is None else validate_matrix(palm_matrix)
    return TactileFrame(
        float(timestamp),
        hand,
        source,
        parsed,
        {finger: _summarize(matrix, units) for finger, matrix in parsed.items()},
        palm,
        PalmStatus.UNAVAILABLE if palm is None else PalmStatus.AVAILABLE,
    )


def parse_sdk_tactile_json(payload: str, hand: str, timestamp: float) -> TactileFrame:
    try:
        raw = json.loads(payload)
    except json.JSONDecodeError as exc:
        raise ValueError(f"invalid SDK tactile JSON: {exc}") from exc
    palm = None
    if isinstance(raw, list):
        if len(raw) != 5:
            raise ValueError("L20 SDK tactile JSON requires five fingertip matrices")
        matrices = dict(zip(FINGERS, raw))
    elif isinstance(raw, dict):
        container = raw.get("matrices", raw)
        if not isinstance(container, dict) or not all(finger in container for finger in FINGERS):
            raise ValueError("L20 SDK tactile JSON requires thumb/index/middle/ring/little")
        matrices = {finger: container[finger] for finger in FINGERS}
        palm = raw.get("palm_matrix")
    else:
        raise ValueError("L20 SDK tactile JSON must be an array or object")
    return _frame(matrices, hand=hand, timestamp=timestamp, source="sdk", units="raw", palm_matrix=palm)


class SimulatedTactileSource:
    def project(self, contacts: Sequence[ContactSample], hand: str, timestamp: float) -> TactileFrame:
        matrices = {finger: np.zeros((12, 6), dtype=np.float32) for finger in FINGERS}
        kernel = np.array([[1, 2, 1], [2, 4, 2], [1, 2, 1]], dtype=np.float32)
        for contact in contacts:
            if contact.finger not in matrices or not math.isfinite(contact.normal_force):
                continue
            force = max(0.0, float(contact.normal_force))
            row = int(round(min(1.0, max(0.0, contact.local_v)) * 11))
            col = int(round(min(1.0, max(0.0, contact.local_u)) * 5))
            r0, r1 = max(0, row - 1), min(12, row + 2)
            c0, c1 = max(0, col - 1), min(6, col + 2)
            cropped = kernel[r0 - (row - 1):3 - ((row + 2) - r1), c0 - (col - 1):3 - ((col + 2) - c1)]
            matrices[contact.finger][r0:r1, c0:c1] += force * cropped / cropped.sum()
        return _frame(matrices, hand=hand, timestamp=timestamp, source="simulated", units="simulated_force")


class TactileReplay:
    def __init__(self, path: Path) -> None:
        self.path = Path(path)

    def __iter__(self) -> Iterator[TactileFrame]:
        for line_number, line in enumerate(self.path.read_text(encoding="utf-8").splitlines(), 1):
            if not line.strip():
                continue
            try:
                data = json.loads(line)
                yield _frame(
                    data["matrices"], hand=data["hand"], timestamp=float(data["timestamp"]),
                    source="replay", units=str(data.get("units", "raw")),
                    palm_matrix=data.get("palm_matrix"),
                )
            except (KeyError, TypeError, ValueError, json.JSONDecodeError) as exc:
                raise ValueError(f"invalid tactile replay line {line_number}: {exc}") from exc
