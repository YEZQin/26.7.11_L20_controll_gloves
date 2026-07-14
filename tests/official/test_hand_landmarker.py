from __future__ import annotations

from dataclasses import dataclass

import numpy as np
import pytest

from l20_official.camera_frames import CameraImageFrame
from l20_official.hand_landmarker import (
    MediaPipeHandAdapter,
    OPERATOR2MANO_LEFT,
    OPERATOR2MANO_RIGHT,
    estimate_wrist_frame,
    normalize_to_mano,
    verify_hand_model,
)
import hashlib
import json
from pathlib import Path


@dataclass
class Landmark:
    x: float
    y: float
    z: float


@dataclass
class Category:
    category_name: str
    score: float


@dataclass
class Result:
    hand_landmarks: list[list[Landmark]]
    hand_world_landmarks: list[list[Landmark]]
    handedness: list[list[Category]]


class FakeLandmarker:
    def __init__(self, result: Result) -> None:
        self.result = result
        self.timestamps: list[int] = []
        self.closed = False

    def detect_for_video(self, image: object, timestamp: int) -> Result:
        self.timestamps.append(timestamp)
        return self.result

    def close(self) -> None:
        self.closed = True


def world_points() -> np.ndarray:
    points = np.zeros((21, 3), dtype=np.float32)
    points[5] = (-0.035, -0.04, 0.005)
    points[9] = (0.0, -0.05, 0.0)
    points[17] = (0.04, -0.035, -0.004)
    for finger, root in ((4, 1), (8, 5), (12, 9), (16, 13), (20, 17)):
        for index in range(root, finger + 1):
            points[index] = points[root] + (0, -0.02 * (index - root), 0.002 * (index - root))
    return points


def result(hand: str) -> Result:
    world = world_points()
    normalized = [Landmark(0.1 + i / 100, 0.2 + i / 100, 0.0) for i in range(21)]
    world_items = [Landmark(*row) for row in world]
    return Result([normalized], [world_items], [[Category(hand.title(), 0.93)]])


def camera_frame(sequence: int = 1) -> CameraImageFrame:
    image = np.zeros((100, 200, 3), dtype=np.uint8)
    image[:, :100, 0] = 10
    return CameraImageFrame(1.0 + sequence / 100, sequence, "camera:0", image)


def test_normalization_matches_upstream_operator_matrices() -> None:
    world = world_points()
    relative = world - world[0]
    wrist = estimate_wrist_frame(relative)
    assert np.allclose(normalize_to_mano(world, "right"), relative @ wrist @ OPERATOR2MANO_RIGHT)
    assert np.allclose(normalize_to_mano(world, "left"), relative @ wrist @ OPERATOR2MANO_LEFT)


def test_degenerate_palm_is_rejected() -> None:
    with pytest.raises(ValueError, match="degenerate"):
        normalize_to_mano(np.zeros((21, 3), dtype=np.float32), "right")


def test_adapter_mirrors_image_and_returns_matching_hand() -> None:
    detector = FakeLandmarker(result("right"))
    adapter = MediaPipeHandAdapter("right", detector, image_factory=lambda item: item)
    output = adapter.process(camera_frame())
    assert output is not None
    assert output.hand == "right"
    assert output.confidence == pytest.approx(0.93)
    assert output.image_rgb[0, 0, 0] == 0
    assert output.image_rgb[0, -1, 0] == 10
    assert output.image_landmarks.shape == (21, 2)


def test_wrong_hand_is_kept_for_display_but_not_control() -> None:
    adapter = MediaPipeHandAdapter("right", FakeLandmarker(result("left")), image_factory=lambda item: item)
    assert adapter.process(camera_frame()) is None
    assert adapter.last_observation is not None
    assert adapter.last_observation.hand == "left"


def test_video_timestamps_are_strictly_increasing_and_close_propagates() -> None:
    detector = FakeLandmarker(result("right"))
    adapter = MediaPipeHandAdapter("right", detector, image_factory=lambda item: item)
    adapter.process(camera_frame(1))
    adapter.process(camera_frame(1))
    assert detector.timestamps[1] > detector.timestamps[0]
    adapter.close()
    assert detector.closed


def test_model_verifier_uses_manifest_size_and_digest(tmp_path: Path) -> None:
    model = tmp_path / "model.task"
    model.write_bytes(b"model")
    manifest = tmp_path / "assets.json"
    manifest.write_text(json.dumps({"hand_landmarker": {"size": 5, "sha256": hashlib.sha256(b"model").hexdigest()}}))
    verify_hand_model(model, manifest_path=manifest)
    model.write_bytes(b"wrong")
    with pytest.raises(ValueError, match="SHA-256"):
        verify_hand_model(model, manifest_path=manifest)

