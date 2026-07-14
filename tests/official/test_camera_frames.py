from __future__ import annotations

import numpy as np
import pytest

from l20_official.camera_frames import (
    CameraDiagnostics,
    CameraDisplayFrame,
    CameraImageFrame,
    DexRetargetResult,
    HandLandmarkFrame,
)
from l20_official.protocol import SDK_URDF_JOINT_TO_SLOT


def image() -> np.ndarray:
    return np.zeros((8, 12, 3), dtype=np.uint8)


def test_camera_image_copies_and_freezes_rgb_data() -> None:
    source = image()
    frame = CameraImageFrame(1.0, 4, "camera:0", source)
    source[0, 0] = 255
    assert frame.image_rgb.flags.writeable is False
    assert frame.image_rgb[0, 0].tolist() == [0, 0, 0]
    with pytest.raises(ValueError, match="HxWx3"):
        CameraImageFrame(1.0, 4, "camera:0", np.zeros((8, 12)))


def test_hand_frame_requires_finite_exact_landmark_shapes() -> None:
    frame = HandLandmarkFrame(
        1.0,
        4,
        "right",
        0.9,
        image(),
        np.zeros((21, 2), dtype=np.float32),
        np.zeros((21, 3), dtype=np.float32),
    )
    assert frame.image_landmarks.flags.writeable is False
    assert frame.mano_landmarks.flags.writeable is False
    with pytest.raises(ValueError, match="21x3"):
        HandLandmarkFrame(1.0, 4, "right", 0.9, image(), np.zeros((21, 2)), np.zeros((20, 3)))


def test_retarget_result_requires_exact_named_q16() -> None:
    names = tuple(SDK_URDF_JOINT_TO_SLOT)
    result = DexRetargetResult(2.0, 7, "right", dict.fromkeys(names, 0.1), 12.0)
    assert tuple(result.q16) == names
    with pytest.raises(ValueError, match="exact q16"):
        DexRetargetResult(2.0, 7, "right", {names[0]: 0.1}, 12.0)


def test_display_frame_validates_diagnostics_and_landmark_count() -> None:
    diagnostics = CameraDiagnostics(
        source="camera:0",
        status="TRACKING",
        service_ready=True,
        capture_fps=30.0,
        landmark_fps=29.0,
        retarget_fps=28.0,
        latency_ms=20.0,
        handedness="right",
        confidence=0.95,
    )
    display = CameraDisplayFrame(3.0, image(), np.zeros((21, 2)), diagnostics)
    assert display.landmark_count == 21
    lost = CameraDisplayFrame(3.1, image(), np.empty((0, 2)), diagnostics)
    assert lost.landmark_count == 0
    with pytest.raises(ValueError, match="confidence"):
        CameraDiagnostics("camera:0", "TRACKING", True, 30, 30, 30, 20, "right", 1.1)
