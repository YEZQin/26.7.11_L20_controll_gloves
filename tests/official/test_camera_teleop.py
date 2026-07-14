from __future__ import annotations

import numpy as np

from l20_official.camera_frames import (
    CameraDiagnostics, CameraDisplayFrame, CameraImageFrame, DexRetargetResult,
    HandLandmarkFrame,
)
from l20_official.camera_teleop import (
    CameraRateTracker, CameraWorkerUpdate, process_camera_frame, start_optimizer,
)
from l20_official.frames import SourceFrame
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


class StartingDex(FakeDex):
    ready = False
    healthy = False

    def request(self, frame):
        raise AssertionError("optimizer request must wait for WSL readiness")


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


def test_matching_hand_is_displayed_while_optimizer_starts() -> None:
    update = process_camera_frame(
        image_frame(), FakeLandmarker(hand_frame()), StartingDex(None),
        OfficialL20Mapper.for_hand("right"), now=5.01,
        overlay=lambda frame, _status: frame.image_rgb.copy(),
    )
    assert update.command_frame is None
    assert update.display is not None and update.display.landmark_count == 21
    assert update.diagnostics.status == "OPTIMIZER_STARTING"
    assert not update.diagnostics.service_ready


def test_live_camera_starts_optimizer_in_background_but_video_waits() -> None:
    class Starter:
        def __init__(self):
            self.calls = []

        def start(self):
            self.calls.append("sync")

        def start_background(self):
            self.calls.append("background")

    camera = Starter()
    video = Starter()
    start_optimizer(camera, live_source=True)
    start_optimizer(video, live_source=False)
    assert camera.calls == ["background"]
    assert video.calls == ["sync"]


def test_rate_tracker_reports_actual_capture_landmark_and_retarget_rates() -> None:
    diagnostics = CameraDiagnostics("camera:0", "TRACKING", True, 0, 0, 0, 4, "right", 0.9)
    display = CameraDisplayFrame(
        0.0, np.zeros((24, 32, 3), np.uint8), np.zeros((21, 2)), diagnostics
    )
    update = CameraWorkerUpdate(
        SourceFrame(
            0.0, 1, "camera", "right", OfficialL20Mapper.for_hand("right").to_command20(result().q16)
        ),
        display,
        diagnostics,
    )
    tracker = CameraRateTracker()
    tracker.apply(update, now=1.0)
    measured = tracker.apply(update, now=1.1)
    assert measured.diagnostics.capture_fps == 10.0
    assert measured.diagnostics.landmark_fps == 10.0
    assert measured.diagnostics.retarget_fps == 10.0
    assert measured.display is not None
    assert measured.display.diagnostics == measured.diagnostics


def test_rate_tracker_expires_old_landmark_and_retarget_activity() -> None:
    diagnostics = CameraDiagnostics("camera:0", "TRACKING_LOST", True, 0, 0, 0, 0, None, 0)
    empty_display = CameraDisplayFrame(
        3.2, np.zeros((24, 32, 3), np.uint8), np.empty((0, 2)), diagnostics
    )
    active = CameraWorkerUpdate(
        SourceFrame(
            0.0, 1, "camera", "right", OfficialL20Mapper.for_hand("right").to_command20(result().q16)
        ),
        CameraDisplayFrame(
            0.0, np.zeros((24, 32, 3), np.uint8), np.zeros((21, 2)), diagnostics
        ),
        diagnostics,
    )
    tracker = CameraRateTracker()
    tracker.apply(active, now=1.0)
    tracker.apply(active, now=1.1)
    expired = tracker.apply(CameraWorkerUpdate(None, empty_display, diagnostics), now=3.2)
    assert expired.diagnostics.landmark_fps == 0.0
    assert expired.diagnostics.retarget_fps == 0.0
