"""Validated messages for the optional camera teleoperation pipeline."""

from __future__ import annotations

from dataclasses import dataclass
import math
from typing import Mapping

import numpy as np

from .protocol import SDK_URDF_JOINT_TO_SLOT


def _identity(timestamp: float, sequence: int) -> None:
    if not math.isfinite(timestamp):
        raise ValueError("timestamp must be finite")
    if sequence < 0:
        raise ValueError("sequence must be non-negative")


def _frozen_image(value: object) -> np.ndarray:
    array = np.array(value, copy=True)
    if array.ndim != 3 or array.shape[2] != 3 or array.dtype != np.uint8:
        raise ValueError("image must be uint8 HxWx3 RGB")
    array.setflags(write=False)
    return array


def _frozen_points(value: object, shape: tuple[int, int]) -> np.ndarray:
    array = np.array(value, dtype=np.float32, copy=True)
    if array.shape != shape or not np.isfinite(array).all():
        dimensions = "x".join(str(item) for item in shape)
        raise ValueError(f"landmarks must be finite {dimensions}")
    array.setflags(write=False)
    return array


def _frozen_display_points(value: object) -> np.ndarray:
    array = np.array(value, dtype=np.float32, copy=True)
    if array.shape not in {(0, 2), (21, 2)} or not np.isfinite(array).all():
        raise ValueError("display landmarks must be finite 0x2 or 21x2")
    array.setflags(write=False)
    return array


@dataclass(frozen=True, slots=True)
class CameraImageFrame:
    timestamp: float
    sequence: int
    source: str
    image_rgb: np.ndarray

    def __post_init__(self) -> None:
        _identity(self.timestamp, self.sequence)
        if not self.source:
            raise ValueError("camera source is required")
        object.__setattr__(self, "image_rgb", _frozen_image(self.image_rgb))


@dataclass(frozen=True, slots=True)
class HandLandmarkFrame:
    timestamp: float
    sequence: int
    hand: str
    confidence: float
    image_rgb: np.ndarray
    image_landmarks: np.ndarray
    mano_landmarks: np.ndarray

    def __post_init__(self) -> None:
        _identity(self.timestamp, self.sequence)
        if self.hand not in {"left", "right"}:
            raise ValueError("hand must be left or right")
        if not math.isfinite(self.confidence) or not 0.0 <= self.confidence <= 1.0:
            raise ValueError("confidence must be within 0..1")
        object.__setattr__(self, "image_rgb", _frozen_image(self.image_rgb))
        object.__setattr__(self, "image_landmarks", _frozen_points(self.image_landmarks, (21, 2)))
        object.__setattr__(self, "mano_landmarks", _frozen_points(self.mano_landmarks, (21, 3)))


@dataclass(frozen=True, slots=True)
class DexRetargetResult:
    timestamp: float
    sequence: int
    hand: str
    q16: Mapping[str, float]
    latency_ms: float

    def __post_init__(self) -> None:
        _identity(self.timestamp, self.sequence)
        if self.hand not in {"left", "right"}:
            raise ValueError("hand must be left or right")
        expected = tuple(SDK_URDF_JOINT_TO_SLOT)
        copied = {str(name): float(value) for name, value in self.q16.items()}
        if tuple(copied) != expected or not all(math.isfinite(value) for value in copied.values()):
            raise ValueError("retarget result must contain finite exact q16 in official order")
        if not math.isfinite(self.latency_ms) or self.latency_ms < 0:
            raise ValueError("latency must be a finite non-negative value")
        object.__setattr__(self, "q16", copied)


@dataclass(frozen=True, slots=True)
class CameraDiagnostics:
    source: str
    status: str
    service_ready: bool
    capture_fps: float
    landmark_fps: float
    retarget_fps: float
    latency_ms: float
    handedness: str | None
    confidence: float
    error: str = ""

    def __post_init__(self) -> None:
        if not self.source or not self.status:
            raise ValueError("camera source and status are required")
        rates = (self.capture_fps, self.landmark_fps, self.retarget_fps, self.latency_ms)
        if not all(math.isfinite(value) and value >= 0 for value in rates):
            raise ValueError("rates and latency must be finite and non-negative")
        if self.handedness not in {None, "left", "right"}:
            raise ValueError("handedness must be left, right or None")
        if not math.isfinite(self.confidence) or not 0 <= self.confidence <= 1:
            raise ValueError("confidence must be within 0..1")


@dataclass(frozen=True, slots=True)
class CameraDisplayFrame:
    timestamp: float
    image_rgb: np.ndarray
    image_landmarks: np.ndarray
    diagnostics: CameraDiagnostics

    def __post_init__(self) -> None:
        if not math.isfinite(self.timestamp):
            raise ValueError("timestamp must be finite")
        object.__setattr__(self, "image_rgb", _frozen_image(self.image_rgb))
        object.__setattr__(self, "image_landmarks", _frozen_display_points(self.image_landmarks))

    @property
    def landmark_count(self) -> int:
        return int(self.image_landmarks.shape[0])
