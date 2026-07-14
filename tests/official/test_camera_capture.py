from __future__ import annotations

from queue import Queue

import numpy as np
import pytest

from l20_official.camera_capture import CameraCapture, publish_latest


class FakeCapture:
    def __init__(self, frames: list[tuple[bool, object]]) -> None:
        self.frames = iter(frames)
        self.released = False
        self.settings: list[tuple[int, float]] = []

    def isOpened(self) -> bool:
        return True

    def read(self):
        return next(self.frames, (False, None))

    def set(self, key: int, value: float) -> bool:
        self.settings.append((key, value))
        return True

    def release(self) -> None:
        self.released = True


def test_capture_converts_bgr_to_rgb_and_releases() -> None:
    bgr = np.zeros((2, 3, 3), dtype=np.uint8)
    bgr[0, 0] = (10, 20, 30)
    fake = FakeCapture([(True, bgr)])
    source = CameraCapture(0, capture_factory=lambda _source: fake)
    with source:
        frame = source.read(timestamp=3.0)
    assert frame is not None and frame.sequence == 0
    assert frame.image_rgb[0, 0].tolist() == [30, 20, 10]
    assert fake.released


def test_unopened_capture_is_rejected() -> None:
    fake = FakeCapture([])
    fake.isOpened = lambda: False
    with pytest.raises(OSError, match="open camera"):
        CameraCapture("missing.mp4", capture_factory=lambda _source: fake).__enter__()


def test_latest_put_replaces_old_value() -> None:
    channel: Queue[str] = Queue(maxsize=1)
    publish_latest(channel, "old")
    publish_latest(channel, "new")
    assert channel.get_nowait() == "new"

