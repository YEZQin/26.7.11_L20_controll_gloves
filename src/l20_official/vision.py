"""Explicit optional vision boundary; the official L20 SDK defines no camera Topic."""

from __future__ import annotations

from dataclasses import dataclass
from typing import Protocol

import numpy as np


@dataclass(frozen=True, slots=True)
class VisionFrame:
    timestamp: float | None
    available: bool
    status: str
    image_rgb: np.ndarray | None


class VisionSource(Protocol):
    def latest(self) -> VisionFrame: ...


class UnconfiguredVisionSource:
    def latest(self) -> VisionFrame:
        return VisionFrame(
            timestamp=None,
            available=False,
            status="官方 SDK 未提供 L20 相机 Topic/数据格式；视觉接口尚未配置",
            image_rgb=None,
        )
