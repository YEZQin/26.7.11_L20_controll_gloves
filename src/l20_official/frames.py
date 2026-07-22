"""Typed messages shared by official L20 input, runtime and dashboard layers."""

from __future__ import annotations

from dataclasses import dataclass
from enum import Enum
import math
from typing import Any

from .protocol import OfficialCommand20


class ControlMode(str, Enum):
    MANUAL = "manual"
    PRESET = "preset"
    CSV = "csv"
    GLOVE = "glove"
    CAMERA = "camera"
    ROS2 = "ros2"
    SPRINGVR = "springvr"
    PICO = "pico"


class SafetyEvent(str, Enum):
    ARM = "arm"
    ESTOP = "estop"
    RESET_ESTOP = "reset_estop"
    HOLD = "hold"
    RESUME = "resume"
    DISARM = "disarm"


@dataclass(frozen=True, slots=True)
class SourceFrame:
    timestamp: float
    sequence: int
    source: str
    hand: str
    command: OfficialCommand20

    def __post_init__(self) -> None:
        if not math.isfinite(self.timestamp):
            raise ValueError("source timestamp must be finite")
        if self.sequence < 0:
            raise ValueError("source sequence must be non-negative")
        if self.hand not in {"left", "right"}:
            raise ValueError("source hand must be left or right")
        if not self.source:
            raise ValueError("source name is required")


@dataclass(frozen=True, slots=True)
class ControlDecision:
    command: OfficialCommand20
    emit: bool
    hold: bool
    estopped: bool
    armed: bool
    mode: ControlMode


@dataclass(frozen=True, slots=True)
class RuntimeSnapshot:
    timestamp: float
    command: OfficialCommand20
    tactile: Any | None = None
    camera: Any | None = None
    armed: bool = False
    hold: bool = False
    estopped: bool = False
    input_mode: str = "manual"
    springvr: Any | None = None
    pico: Any | None = None
