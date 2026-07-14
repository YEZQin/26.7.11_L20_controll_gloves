from __future__ import annotations

import os
from queue import Queue

import numpy as np

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")

from PyQt5 import QtWidgets

from l20_official.dashboard import ControlStationWindow, DashboardQueues
from l20_official.dashboard_model import DashboardState
from l20_official.camera_frames import CameraDiagnostics, CameraDisplayFrame
from l20_official.frames import RuntimeSnapshot
from l20_official.protocol import OfficialCommand20


def app() -> QtWidgets.QApplication:
    return QtWidgets.QApplication.instance() or QtWidgets.QApplication([])


def queues() -> DashboardQueues:
    return DashboardQueues(Queue(maxsize=1), Queue(), Queue(maxsize=1), Queue(maxsize=1))


def test_dashboard_has_five_tabs_and_twenty_sliders() -> None:
    application = app()
    window = ControlStationWindow(queues(), DashboardState.initial("right"))
    assert [window.tabs.tabText(i) for i in range(window.tabs.count())] == [
        "关节控制", "触觉传感", "原始轨迹", "遥操作与诊断", "摄像头遥操"
    ]
    assert len(window.joint_sliders) == 20
    assert all(not window.joint_sliders[i].isEnabled() for i in range(11, 15))
    assert "HARDWARE OUTPUT DISABLED" in window.banner.text()
    window.close()
    application.processEvents()


def test_dashboard_has_five_heatmaps_waveforms_and_unavailable_palm() -> None:
    application = app()
    window = ControlStationWindow(queues(), DashboardState.initial("left"))
    expected = {"thumb", "index", "middle", "ring", "little"}
    assert set(window.tactile_images) == expected
    assert set(window.tactile_curves) == expected
    assert "无掌心压力" in window.palm_status.text()
    window.close()
    application.processEvents()


def test_slider_change_coalesces_to_latest_command() -> None:
    application = app()
    channel = queues()
    window = ControlStationWindow(channel, DashboardState.initial("right"))
    window.joint_sliders[0].setValue(10)
    window.joint_sliders[0].setValue(20)
    window._publish_manual_frame()
    command = channel.control.get_nowait()
    assert command.values[0] == 20
    window.close()
    application.processEvents()


def test_empty_snapshot_queue_does_not_close_dashboard() -> None:
    application = app()
    window = ControlStationWindow(queues(), DashboardState.initial("right"))
    window.show()
    application.processEvents()
    window._consume_snapshots()
    assert window.isVisible()
    window.close()


def test_runtime_snapshot_updates_raw_trajectory() -> None:
    application = app()
    channel = queues()
    window = ControlStationWindow(channel, DashboardState.initial("right"))
    channel.snapshots.put(RuntimeSnapshot(0.25, OfficialCommand20.from_values([20] * 20), None))
    window._consume_snapshots()
    assert tuple(window.trajectory_history[0]) == (20.0,)
    window.close()
    application.processEvents()


def test_runtime_snapshot_exposes_real_camera_control_state_at_top() -> None:
    application = app()
    channel = queues()
    window = ControlStationWindow(channel, DashboardState.initial("right", input_mode="camera"))
    channel.snapshots.put(RuntimeSnapshot(
        0.25,
        OfficialCommand20.from_values([20] * 20),
        armed=True,
        hold=False,
        estopped=False,
        input_mode="camera",
    ))

    window._consume_snapshots()

    assert "ARMED" in window.camera_control_status.text()
    assert "输入: camera" in window.diagnostics.text()
    assert window.camera_layout.indexOf(window.camera_control_bar) < window.camera_layout.indexOf(window.camera_image)
    assert window.preview_window is not None
    assert "ARMED" in window.preview_window.control_status.text()
    assert (
        window.preview_window.centralWidget().layout().indexOf(window.preview_window.control_bar)
        < window.preview_window.centralWidget().layout().indexOf(window.preview_window.camera_image)
    )
    window.close()
    application.processEvents()


def test_camera_snapshot_renders_image_landmarks_and_service_status() -> None:
    application = app()
    channel = queues()
    window = ControlStationWindow(channel, DashboardState.initial("right"))
    diagnostics = CameraDiagnostics("camera:0", "TRACKING", True, 30, 29, 28, 12, "right", 0.95)
    camera = CameraDisplayFrame(0.25, np.zeros((24, 32, 3), np.uint8), np.zeros((21, 2)), diagnostics)
    channel.snapshots.put(RuntimeSnapshot(0.25, OfficialCommand20.from_values([20] * 20), None, camera))
    window._consume_snapshots()
    assert window.camera_image.pixmap() is not None
    assert "21/21" in window.camera_status.text()
    assert "WSL READY" in window.camera_status.text()
    window.close()
    application.processEvents()


def test_camera_queue_updates_without_a_runtime_snapshot() -> None:
    application = app()
    channel = queues()
    window = ControlStationWindow(channel, DashboardState.initial("right"))
    diagnostics = CameraDiagnostics("camera:0", "TRACKING", True, 30, 29, 28, 12, "right", 0.95)
    camera = CameraDisplayFrame(0.25, np.zeros((24, 32, 3), np.uint8), np.zeros((21, 2)), diagnostics)
    channel.camera.put(camera)
    window._consume_snapshots()
    assert window.camera_image.pixmap() is not None
    window.close()
    application.processEvents()


def test_camera_tab_has_direct_arm_button() -> None:
    application = app()
    channel = queues()
    window = ControlStationWindow(channel, DashboardState.initial("right"))
    window.camera_arm_button.click()
    assert channel.events.get_nowait().value == "arm"
    window.close()
    application.processEvents()


def test_camera_mode_immediately_shows_independent_preview_window() -> None:
    application = app()
    window = ControlStationWindow(queues(), DashboardState.initial("right", input_mode="camera"))
    window.show()
    application.processEvents()
    assert window.preview_window is not None
    assert window.preview_window.isVisible()
    assert "L20 相机" in window.preview_window.windowTitle()
    window.close()
    application.processEvents()


def test_camera_frame_updates_tab_and_independent_preview() -> None:
    application = app()
    channel = queues()
    window = ControlStationWindow(channel, DashboardState.initial("right", input_mode="camera"))
    diagnostics = CameraDiagnostics("camera:0", "TRACKING", True, 30, 29, 28, 12, "right", 0.95)
    camera = CameraDisplayFrame(0.25, np.zeros((24, 32, 3), np.uint8), np.zeros((21, 2)), diagnostics)
    channel.camera.put(camera)
    window._consume_snapshots()
    assert window.camera_image.pixmap() is not None
    assert window.preview_window is not None
    assert window.preview_window.camera_image.pixmap() is not None
    assert "21/21" in window.preview_window.camera_status.text()
    window.close()
    application.processEvents()
