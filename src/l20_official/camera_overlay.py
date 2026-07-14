"""Deterministic MediaPipe skeleton overlay for the Qt camera tab."""

from __future__ import annotations

from typing import Any

import numpy as np

from .camera_frames import HandLandmarkFrame


HAND_CONNECTIONS = (
    (0, 1), (1, 2), (2, 3), (3, 4),
    (0, 5), (5, 6), (6, 7), (7, 8),
    (5, 9), (9, 10), (10, 11), (11, 12),
    (9, 13), (13, 14), (14, 15), (15, 16),
    (13, 17), (17, 18), (18, 19), (19, 20),
)


def draw_hand_overlay(
    frame: HandLandmarkFrame,
    status: str,
    *,
    cv_module: Any | None = None,
) -> np.ndarray:
    if cv_module is None:
        try:
            import cv2 as cv_module
        except ImportError as exc:
            raise RuntimeError("OpenCV is unavailable; install the camera extra") from exc
    image = np.ascontiguousarray(frame.image_rgb.copy())
    points = np.rint(frame.image_landmarks).astype(int)
    for start, end in HAND_CONNECTIONS:
        cv_module.line(image, tuple(points[start]), tuple(points[end]), (64, 220, 64), 2, cv_module.LINE_AA)
    for point in points:
        cv_module.circle(image, tuple(point), 4, (255, 64, 64), -1, cv_module.LINE_AA)
    label = f"{frame.hand.upper()} {frame.confidence:.2f} / {status}"
    cv_module.putText(image, label, (12, 28), cv_module.FONT_HERSHEY_SIMPLEX, 0.7, (255, 255, 255), 2, cv_module.LINE_AA)
    return image
