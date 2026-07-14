from __future__ import annotations

import numpy as np

from l20_official.camera_frames import HandLandmarkFrame
from l20_official.camera_overlay import HAND_CONNECTIONS, draw_hand_overlay


class FakeCv:
    FONT_HERSHEY_SIMPLEX = 0
    LINE_AA = 0

    def __init__(self) -> None:
        self.circles = 0
        self.lines = 0
        self.labels = 0

    def circle(self, image, *args, **kwargs):
        self.circles += 1
        return image

    def line(self, image, *args, **kwargs):
        self.lines += 1
        return image

    def putText(self, image, *args, **kwargs):
        self.labels += 1
        return image


def test_overlay_draws_21_points_20_connections_and_label() -> None:
    points = np.column_stack((np.arange(21) + 5, np.arange(21) + 7))
    frame = HandLandmarkFrame(1.0, 1, "right", 0.9, np.zeros((50, 50, 3), np.uint8), points, np.zeros((21, 3)))
    fake = FakeCv()
    output = draw_hand_overlay(frame, "TRACKING", cv_module=fake)
    assert len(HAND_CONNECTIONS) == 20
    assert (fake.circles, fake.lines, fake.labels) == (21, 20, 1)
    assert output.flags.c_contiguous
    assert output is not frame.image_rgb

