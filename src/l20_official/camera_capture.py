"""OpenCV camera/video acquisition without owning a display event loop."""

from __future__ import annotations

from pathlib import Path
from queue import Empty, Full
from typing import Any, Callable

import numpy as np

from .camera_frames import CameraImageFrame


def publish_latest(channel: Any, value: object) -> None:
    try:
        channel.put_nowait(value)
        return
    except Full:
        pass
    try:
        channel.get_nowait()
    except Empty:
        pass
    try:
        channel.put_nowait(value)
    except Full:
        pass


def _open_cv(source: int | str) -> Any:
    try:
        import cv2
    except ImportError as exc:
        raise RuntimeError("OpenCV is unavailable; install the camera extra") from exc
    return cv2.VideoCapture(source)


class CameraCapture:
    def __init__(
        self,
        source: int | str | Path,
        *,
        width: int = 1280,
        height: int = 720,
        fps: float = 30.0,
        capture_factory: Callable[[int | str], Any] = _open_cv,
    ) -> None:
        if width < 1 or height < 1 or fps <= 0:
            raise ValueError("camera dimensions and fps must be positive")
        self.source = int(source) if isinstance(source, str) and source.isdecimal() else source
        self.description = f"camera:{self.source}" if isinstance(self.source, int) else f"video:{self.source}"
        self._capture = capture_factory(str(self.source) if isinstance(self.source, Path) else self.source)
        self.width, self.height, self.fps = width, height, float(fps)
        self.sequence = 0
        self.closed = False

    def __enter__(self) -> "CameraCapture":
        if not self._capture.isOpened():
            self.close()
            raise OSError(f"could not open camera/video source {self.source}")
        for key, value in ((3, self.width), (4, self.height), (5, self.fps)):
            self._capture.set(key, float(value))
        return self

    def read(self, *, timestamp: float) -> CameraImageFrame | None:
        ok, bgr = self._capture.read()
        if not ok or bgr is None:
            return None
        array = np.asarray(bgr)
        if array.ndim != 3 or array.shape[2] != 3:
            raise ValueError("OpenCV frame must be HxWx3")
        rgb = np.ascontiguousarray(array[:, :, ::-1], dtype=np.uint8)
        frame = CameraImageFrame(timestamp, self.sequence, self.description, rgb)
        self.sequence += 1
        return frame

    def close(self) -> None:
        if not self.closed:
            self.closed = True
            self._capture.release()

    def __exit__(self, *_args: object) -> None:
        self.close()

