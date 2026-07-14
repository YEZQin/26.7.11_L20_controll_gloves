"""Isolated camera-to-L20 command pipeline."""

from __future__ import annotations

from collections import deque
from dataclasses import dataclass, replace
from pathlib import Path
import time
from typing import Any
from typing import Callable

import numpy as np

from .camera_capture import CameraCapture, publish_latest
from .camera_frames import CameraDiagnostics, CameraDisplayFrame
from .camera_overlay import draw_hand_overlay
from .dex_service import DexRetargetClient
from .frames import SourceFrame
from .hand_landmarker import MediaPipeHandAdapter, create_landmarker
from .protocol import OfficialL20Mapper


@dataclass(frozen=True, slots=True)
class CameraWorkerConfig:
    hand: str
    source: str = "0"
    model_path: Path = Path("assets/models/hand_landmarker.task")
    width: int = 1280
    height: int = 720
    fps: float = 30.0
    project_root: Path = Path(".")

    def __post_init__(self) -> None:
        if self.hand not in {"left", "right"}:
            raise ValueError("hand must be left or right")
        if self.width < 1 or self.height < 1 or self.fps <= 0:
            raise ValueError("camera dimensions and fps must be positive")


@dataclass(frozen=True, slots=True)
class CameraWorkerUpdate:
    command_frame: SourceFrame | None
    display: CameraDisplayFrame | None
    diagnostics: CameraDiagnostics
    fatal: str | None = None


class CameraRateTracker:
    def __init__(self, *, window_seconds: float = 2.0) -> None:
        self.window_seconds = window_seconds
        self._capture: deque[float] = deque(maxlen=60)
        self._landmark: deque[float] = deque(maxlen=60)
        self._retarget: deque[float] = deque(maxlen=60)

    @staticmethod
    def _fps(samples: deque[float]) -> float:
        if len(samples) < 2 or samples[-1] <= samples[0]:
            return 0.0
        return round((len(samples) - 1) / (samples[-1] - samples[0]), 1)

    def apply(self, update: CameraWorkerUpdate, *, now: float) -> CameraWorkerUpdate:
        self._capture.append(now)
        if update.display is not None and update.display.landmark_count:
            self._landmark.append(now)
        if update.command_frame is not None:
            self._retarget.append(now)
        cutoff = now - self.window_seconds
        for samples in (self._capture, self._landmark, self._retarget):
            while samples and samples[0] < cutoff:
                samples.popleft()
        diagnostics = replace(
            update.diagnostics,
            capture_fps=self._fps(self._capture),
            landmark_fps=self._fps(self._landmark),
            retarget_fps=self._fps(self._retarget),
        )
        display = (
            replace(update.display, diagnostics=diagnostics)
            if update.display is not None else None
        )
        return replace(update, display=display, diagnostics=diagnostics)


def start_optimizer(dex: Any, *, live_source: bool) -> None:
    if live_source:
        dex.start_background()
    else:
        dex.start()


def _diagnostics(
    source: str,
    status: str,
    observation: Any,
    dex: Any,
    latency_ms: float = 0.0,
    error: str = "",
) -> CameraDiagnostics:
    return CameraDiagnostics(
        source=source,
        status=status,
        service_ready=bool(getattr(dex, "healthy", False)),
        capture_fps=0.0,
        landmark_fps=0.0,
        retarget_fps=0.0,
        latency_ms=max(0.0, latency_ms),
        handedness=getattr(observation, "hand", None),
        confidence=float(getattr(observation, "confidence", 0.0)),
        error=error,
    )


def process_camera_frame(
    image: Any,
    landmarker: Any,
    dex: Any,
    mapper: OfficialL20Mapper,
    *,
    now: float,
    overlay: Callable[[Any, str], np.ndarray] = draw_hand_overlay,
) -> CameraWorkerUpdate:
    hand = landmarker.process(image)
    observation = hand if hand is not None else landmarker.last_observation
    if hand is None:
        status = "WRONG_HAND" if observation is not None else "TRACKING_LOST"
        diagnostics = _diagnostics(image.source, status, observation, dex, error=getattr(dex, "last_error", ""))
        if observation is None:
            rgb = np.ascontiguousarray(image.image_rgb[:, ::-1])
            points = np.empty((0, 2), dtype=np.float32)
        else:
            rgb = overlay(observation, status)
            points = observation.image_landmarks
        return CameraWorkerUpdate(None, CameraDisplayFrame(now, rgb, points, diagnostics), diagnostics)

    ready = bool(getattr(dex, "ready", getattr(dex, "healthy", False)))
    if not ready:
        error = getattr(dex, "last_error", "")
        status = "OPTIMIZER_ERROR" if error else "OPTIMIZER_STARTING"
        diagnostics = _diagnostics(image.source, status, hand, dex, error=error)
        display = CameraDisplayFrame(now, overlay(hand, status), hand.image_landmarks, diagnostics)
        return CameraWorkerUpdate(None, display, diagnostics)

    dex.request(hand)
    result = dex.poll_latest(now=now)
    error = getattr(dex, "last_error", "")
    status = "TRACKING" if result is not None else ("OPTIMIZER_WAIT" if not error else "OPTIMIZER_ERROR")
    diagnostics = _diagnostics(image.source, status, hand, dex, getattr(result, "latency_ms", 0.0), error)
    display = CameraDisplayFrame(now, overlay(hand, status), hand.image_landmarks, diagnostics)
    command_frame = None
    if result is not None:
        command_frame = SourceFrame(
            result.timestamp, result.sequence, "camera", result.hand, mapper.to_command20(result.q16)
        )
    return CameraWorkerUpdate(command_frame, display, diagnostics)


def run_camera_worker(config: CameraWorkerConfig, output_queue: Any, stop_event: Any) -> None:
    dex: DexRetargetClient | None = None
    adapter: MediaPipeHandAdapter | None = None
    try:
        source: int | str = int(config.source) if config.source.isdecimal() else config.source
        capture = CameraCapture(source, width=config.width, height=config.height, fps=config.fps)
        with capture:
            adapter = MediaPipeHandAdapter(config.hand, create_landmarker(config.model_path))
            dex = DexRetargetClient(config.hand, project_root=config.project_root)
            start_optimizer(dex, live_source=isinstance(source, int))
            mapper = OfficialL20Mapper.for_hand(config.hand)
            rates = CameraRateTracker()
            period = 1.0 / config.fps
            while not stop_event.is_set():
                started = time.monotonic()
                image = capture.read(timestamp=started)
                if image is None:
                    diagnostics = _diagnostics(capture.description, "CAMERA_EOF", None, dex, error="camera source ended")
                    publish_latest(output_queue, CameraWorkerUpdate(None, None, diagnostics, "camera source ended"))
                    return
                update = process_camera_frame(image, adapter, dex, mapper, now=time.monotonic())
                publish_latest(output_queue, rates.apply(update, now=time.monotonic()))
                remaining = period - (time.monotonic() - started)
                if remaining > 0:
                    stop_event.wait(remaining)
    except Exception as exc:
        diagnostics = CameraDiagnostics(
            source=f"camera:{config.source}", status="FATAL", service_ready=False,
            capture_fps=0, landmark_fps=0, retarget_fps=0, latency_ms=0,
            handedness=None, confidence=0, error=str(exc),
        )
        publish_latest(output_queue, CameraWorkerUpdate(None, None, diagnostics, str(exc)))
    finally:
        if dex is not None:
            dex.close()
        if adapter is not None:
            adapter.close()
