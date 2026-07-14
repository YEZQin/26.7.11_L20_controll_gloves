"""MediaPipe Tasks adapter with the dex-retargeting MANO convention."""

from __future__ import annotations

from pathlib import Path
from typing import Any, Callable
import hashlib
import json
import urllib.request

import numpy as np

from .camera_frames import CameraImageFrame, HandLandmarkFrame


OPERATOR2MANO_RIGHT = np.array(
    ((0, 0, -1), (-1, 0, 0), (0, 1, 0)), dtype=np.float32
)
OPERATOR2MANO_LEFT = np.array(
    ((0, 0, -1), (1, 0, 0), (0, -1, 0)), dtype=np.float32
)


def _default_root() -> Path:
    return Path(__file__).resolve().parents[2]


def camera_asset_manifest(path: Path | None = None) -> dict[str, Any]:
    manifest_path = path or _default_root() / "config" / "camera_assets.json"
    return json.loads(manifest_path.read_text(encoding="utf-8"))


def verify_hand_model(model_path: Path, *, manifest_path: Path | None = None) -> None:
    expected = camera_asset_manifest(manifest_path)["hand_landmarker"]
    model = Path(model_path)
    if not model.is_file():
        raise ValueError(f"MediaPipe hand model is missing: {model}")
    if model.stat().st_size != int(expected["size"]):
        raise ValueError("MediaPipe model byte count mismatch")
    digest = hashlib.sha256(model.read_bytes()).hexdigest()
    if digest != expected["sha256"]:
        raise ValueError("MediaPipe model SHA-256 mismatch")


def install_hand_model(destination: Path) -> Path:
    target = Path(destination)
    expected = camera_asset_manifest()["hand_landmarker"]
    if target.is_file():
        verify_hand_model(target)
        return target
    target.parent.mkdir(parents=True, exist_ok=True)
    temporary = target.with_suffix(target.suffix + ".download")
    try:
        urllib.request.urlretrieve(expected["url"], temporary)
        verify_hand_model(temporary)
        temporary.replace(target)
    finally:
        temporary.unlink(missing_ok=True)
    return target


def estimate_wrist_frame(keypoints: np.ndarray) -> np.ndarray:
    points = np.asarray(keypoints, dtype=np.float32)
    if points.shape != (21, 3) or not np.isfinite(points).all():
        raise ValueError("keypoints must be finite 21x3")
    palm = points[[0, 5, 9]].copy()
    x_vector = palm[0] - palm[2]
    centered = palm - palm.mean(axis=0, keepdims=True)
    _u, singular, axes = np.linalg.svd(centered)
    if singular[0] < 1e-7 or np.linalg.norm(x_vector) < 1e-7:
        raise ValueError("degenerate palm landmarks")
    normal = axes[2]
    x_axis = x_vector - np.dot(x_vector, normal) * normal
    length = np.linalg.norm(x_axis)
    if length < 1e-7:
        raise ValueError("degenerate palm landmarks")
    x_axis /= length
    z_axis = np.cross(x_axis, normal)
    if np.dot(z_axis, centered[1] - centered[2]) < 0:
        normal *= -1
        z_axis *= -1
    return np.stack((x_axis, normal, z_axis), axis=1).astype(np.float32)


def normalize_to_mano(world: np.ndarray, hand: str) -> np.ndarray:
    points = np.asarray(world, dtype=np.float32)
    if hand not in {"left", "right"}:
        raise ValueError("hand must be left or right")
    if points.shape != (21, 3) or not np.isfinite(points).all():
        raise ValueError("world landmarks must be finite 21x3")
    relative = points - points[0]
    wrist = estimate_wrist_frame(relative)
    operator = OPERATOR2MANO_RIGHT if hand == "right" else OPERATOR2MANO_LEFT
    return relative @ wrist @ operator


def _default_image_factory(rgb: np.ndarray) -> Any:
    try:
        import mediapipe as mp
    except ImportError as exc:
        raise RuntimeError("MediaPipe is unavailable; install the camera extra") from exc
    return mp.Image(image_format=mp.ImageFormat.SRGB, data=rgb)


def create_landmarker(model_path: Path, *, num_hands: int = 2) -> Any:
    verify_hand_model(model_path)
    try:
        import mediapipe as mp
    except ImportError as exc:
        raise RuntimeError("MediaPipe is unavailable; install the camera extra") from exc
    options = mp.tasks.vision.HandLandmarkerOptions(
        base_options=mp.tasks.BaseOptions(model_asset_path=str(model_path)),
        running_mode=mp.tasks.vision.RunningMode.VIDEO,
        num_hands=num_hands,
        min_hand_detection_confidence=0.5,
        min_hand_presence_confidence=0.5,
        min_tracking_confidence=0.5,
    )
    return mp.tasks.vision.HandLandmarker.create_from_options(options)


def _xyz(items: list[Any]) -> np.ndarray:
    return np.asarray([(item.x, item.y, item.z) for item in items], dtype=np.float32)


class MediaPipeHandAdapter:
    def __init__(
        self,
        hand: str,
        landmarker: Any,
        *,
        image_factory: Callable[[np.ndarray], Any] = _default_image_factory,
    ) -> None:
        if hand not in {"left", "right"}:
            raise ValueError("hand must be left or right")
        self.hand = hand
        self.landmarker = landmarker
        self.image_factory = image_factory
        self.last_observation: HandLandmarkFrame | None = None
        self._last_timestamp_ms = -1

    def process(self, frame: CameraImageFrame) -> HandLandmarkFrame | None:
        mirrored = np.ascontiguousarray(frame.image_rgb[:, ::-1])
        timestamp_ms = max(self._last_timestamp_ms + 1, int(round(frame.timestamp * 1000)))
        self._last_timestamp_ms = timestamp_ms
        result = self.landmarker.detect_for_video(self.image_factory(mirrored), timestamp_ms)
        candidates: list[HandLandmarkFrame] = []
        for image_items, world_items, categories in zip(
            result.hand_landmarks, result.hand_world_landmarks, result.handedness, strict=True
        ):
            if not categories:
                continue
            category = max(categories, key=lambda item: float(item.score))
            detected = str(category.category_name).lower()
            if detected not in {"left", "right"}:
                continue
            image_normalized = _xyz(image_items)
            height, width = mirrored.shape[:2]
            image_points = image_normalized[:, :2] * np.array((width, height), dtype=np.float32)
            world = _xyz(world_items)
            try:
                mano = normalize_to_mano(world, detected)
            except ValueError:
                continue
            candidates.append(
                HandLandmarkFrame(
                    frame.timestamp,
                    frame.sequence,
                    detected,
                    float(category.score),
                    mirrored,
                    image_points,
                    mano,
                )
            )
        if not candidates:
            self.last_observation = None
            return None
        matching = [item for item in candidates if item.hand == self.hand]
        selected = max(matching or candidates, key=lambda item: item.confidence)
        self.last_observation = selected
        return selected if selected.hand == self.hand else None

    def close(self) -> None:
        close = getattr(self.landmarker, "close", None)
        if close is not None:
            close()

    def __enter__(self) -> "MediaPipeHandAdapter":
        return self

    def __exit__(self, *_args: object) -> None:
        self.close()
