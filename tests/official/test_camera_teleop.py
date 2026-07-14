from __future__ import annotations

import numpy as np

from l20_official.camera_frames import CameraImageFrame, DexRetargetResult, HandLandmarkFrame
from l20_official.camera_teleop import process_camera_frame
from l20_official.protocol import OfficialL20Mapper, SDK_URDF_JOINT_TO_SLOT


def image_frame() -> CameraImageFrame:
    return CameraImageFrame(5.0, 7, "camera:0", np.zeros((40, 60, 3), np.uint8))


def hand_frame(hand: str = "right") -> HandLandmarkFrame:
    points = np.column_stack((np.arange(21) + 2, np.arange(21) + 3))
    return HandLandmarkFrame(5.0, 7, hand, 0.9, np.zeros((40, 60, 3), np.uint8), points, np.zeros((21, 3)))


class FakeLandmarker:
    def __init__(self, output):
        self.output = output
        self.last_observation = output

    def process(self, _frame):
        return self.output


class FakeDex:
    healthy = True
    last_error = ""

    def __init__(self, result):
        self.result = result
        self.requested = []

    def request(self, frame):
        self.requested.append(frame)

    def poll_latest(self, *, now):
        return self.result


def result() -> DexRetargetResult:
    q16 = {name: 0.05 for name in SDK_URDF_JOINT_TO_SLOT}
    return DexRetargetResult(5.0, 7, "right", q16, 4.0)


def test_pipeline_maps_named_q16_to_camera_source_frame() -> None:
    dex = FakeDex(result())
    update = process_camera_frame(
        image_frame(), FakeLandmarker(hand_frame()), dex, OfficialL20Mapper.for_hand("right"),
        now=5.01, overlay=lambda frame, _status: frame.image_rgb.copy(),
    )
    assert update.command_frame is not None
    assert update.command_frame.source == "camera"
    assert update.command_frame.command == OfficialL20Mapper.for_hand("right").to_command20(result().q16)
    assert update.display is not None and update.display.landmark_count == 21
    assert dex.requested


def test_lost_or_wrong_hand_has_display_but_no_command() -> None:
    detector = FakeLandmarker(None)
    detector.last_observation = hand_frame("left")
    update = process_camera_frame(
        image_frame(), detector, FakeDex(None), OfficialL20Mapper.for_hand("right"),
        now=5.01, overlay=lambda frame, _status: frame.image_rgb.copy(),
    )
    assert update.command_frame is None
    assert update.display is not None
    assert update.diagnostics.status == "WRONG_HAND"
