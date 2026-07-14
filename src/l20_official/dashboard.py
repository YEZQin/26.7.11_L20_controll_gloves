"""Five-tab PyQt control station for official L20 simulation and sensors."""

from __future__ import annotations

from collections import deque
from dataclasses import dataclass, replace
from queue import Empty, Full
from typing import Any

import numpy as np
from PyQt5 import QtCore, QtGui, QtWidgets
import pyqtgraph as pg

from .dashboard_model import DashboardReducer, DashboardState
from .camera_frames import CameraDisplayFrame
from .frames import RuntimeSnapshot, SafetyEvent
from .tactile import FINGERS, TactileFrame, display_matrix


@dataclass(frozen=True, slots=True)
class DashboardQueues:
    snapshots: Any
    events: Any
    control: Any
    camera: Any | None = None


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


def _update_camera_widgets(
    frame: CameraDisplayFrame,
    image_label: QtWidgets.QLabel,
    status_label: QtWidgets.QLabel,
) -> None:
    rgb = np.ascontiguousarray(frame.image_rgb)
    height, width = rgb.shape[:2]
    image = QtGui.QImage(
        rgb.data, width, height, int(rgb.strides[0]), QtGui.QImage.Format_RGB888
    ).copy()
    pixmap = QtGui.QPixmap.fromImage(image).scaled(
        image_label.size(), QtCore.Qt.KeepAspectRatio, QtCore.Qt.SmoothTransformation
    )
    image_label.setPixmap(pixmap)
    item = frame.diagnostics
    service = "WSL READY" if item.service_ready else "WSL NOT READY"
    hand = item.handedness or "none"
    status_label.setText(
        f"{item.status} / {service} / landmarks={frame.landmark_count}/21 / "
        f"hand={hand} confidence={item.confidence:.2f}\n"
        f"capture={item.capture_fps:.1f} FPS landmark={item.landmark_fps:.1f} FPS "
        f"retarget={item.retarget_fps:.1f} FPS latency={item.latency_ms:.1f} ms\n"
        f"source={item.source} {item.error}".rstrip()
    )


def _update_control_status(label: QtWidgets.QLabel, snapshot: RuntimeSnapshot) -> None:
    if snapshot.estopped:
        text = "ESTOP / 急停已触发"
        background = "#a40000"
    elif snapshot.hold:
        text = "HOLD / 控制保持"
        background = "#8a5a00"
    elif snapshot.armed:
        text = "ARMED / 手势正在驱动仿真"
        background = "#176b32"
    else:
        text = "DISARMED / 等待有效手势"
        background = "#8b1a1a"
    label.setText(text)
    label.setStyleSheet(
        f"background:{background};color:white;font-weight:bold;padding:8px"
    )


class CameraPreviewWindow(QtWidgets.QMainWindow):
    def __init__(self, queues: DashboardQueues, hand: str) -> None:
        super().__init__()
        self.setWindowTitle(f"LinkerHand L20 相机与手部骨骼 - {hand}")
        self.resize(960, 700)
        central = QtWidgets.QWidget()
        layout = QtWidgets.QVBoxLayout(central)
        self.control_bar = QtWidgets.QWidget()
        control_layout = QtWidgets.QHBoxLayout(self.control_bar)
        control_layout.setContentsMargins(0, 0, 0, 0)
        self.control_status = QtWidgets.QLabel("DISARMED / 等待有效手势")
        self.control_status.setStyleSheet(
            "background:#8b1a1a;color:white;font-weight:bold;padding:8px"
        )
        self.arm_button = QtWidgets.QPushButton("武装摄像头遥操")
        self.arm_button.clicked.connect(
            lambda _checked=False: queues.events.put(SafetyEvent.ARM)
        )
        control_layout.addWidget(self.control_status, 1)
        control_layout.addWidget(self.arm_button)
        self.camera_image = QtWidgets.QLabel("正在启动摄像头与 MediaPipe…")
        self.camera_image.setAlignment(QtCore.Qt.AlignCenter)
        self.camera_image.setMinimumSize(480, 320)
        self.camera_status = QtWidgets.QLabel("CAMERA STARTING / WSL STARTING / DISARMED")
        self.camera_status.setWordWrap(True)
        layout.addWidget(self.control_bar)
        layout.addWidget(self.camera_image, 1)
        layout.addWidget(self.camera_status)
        self.setCentralWidget(central)

    def update_camera(self, frame: CameraDisplayFrame) -> None:
        _update_camera_widgets(frame, self.camera_image, self.camera_status)

    def update_control_state(self, snapshot: RuntimeSnapshot) -> None:
        _update_control_status(self.control_status, snapshot)


class ControlStationWindow(QtWidgets.QMainWindow):
    def __init__(self, queues: DashboardQueues, state: DashboardState) -> None:
        super().__init__()
        self.queues = queues
        self.reducer = DashboardReducer(state)
        self.setWindowTitle(f"LinkerHand L20 官方仿真控制站 - {state.hand}")
        self.resize(1280, 900)
        central = QtWidgets.QWidget()
        layout = QtWidgets.QVBoxLayout(central)
        self.banner = QtWidgets.QLabel("SIMULATION ONLY / HARDWARE OUTPUT DISABLED")
        self.banner.setAlignment(QtCore.Qt.AlignCenter)
        self.banner.setStyleSheet("background:#a40000;color:white;font-weight:bold;padding:8px")
        layout.addWidget(self.banner)
        self.tabs = QtWidgets.QTabWidget()
        layout.addWidget(self.tabs)
        self.setCentralWidget(central)
        self._build_joint_tab(state)
        self._build_tactile_tab()
        self._build_trajectory_tab()
        self._build_diagnostics_tab(state)
        self._build_camera_tab()
        self.preview_window: CameraPreviewWindow | None = None
        if state.input_mode == "camera":
            self.preview_window = CameraPreviewWindow(queues, state.hand)
            self.preview_window.show()
        self.control_timer = QtCore.QTimer(self)
        self.control_timer.setSingleShot(True)
        self.control_timer.setInterval(33)
        self.control_timer.timeout.connect(self._publish_manual_frame)
        self.poll_timer = QtCore.QTimer(self)
        self.poll_timer.timeout.connect(self._consume_snapshots)
        self.poll_timer.start(33)

    def _build_joint_tab(self, state: DashboardState) -> None:
        page = QtWidgets.QWidget()
        form = QtWidgets.QGridLayout(page)
        self.joint_sliders: list[QtWidgets.QSlider] = []
        self.joint_values: list[QtWidgets.QLabel] = []
        for row, item in enumerate(state.sliders):
            label = QtWidgets.QLabel(item.label)
            slider = QtWidgets.QSlider(QtCore.Qt.Horizontal)
            slider.setRange(0, 255)
            slider.setValue(round(item.value))
            slider.setEnabled(item.enabled)
            value = QtWidgets.QLabel(str(round(item.value)))
            slider.valueChanged.connect(lambda current, slot=item.slot: self._slider_changed(slot, current))
            form.addWidget(label, row, 0)
            form.addWidget(slider, row, 1)
            form.addWidget(value, row, 2)
            self.joint_sliders.append(slider)
            self.joint_values.append(value)
        scroll = QtWidgets.QScrollArea()
        scroll.setWidgetResizable(True)
        scroll.setWidget(page)
        self.tabs.addTab(scroll, "关节控制")

    def _build_tactile_tab(self) -> None:
        page = QtWidgets.QWidget()
        layout = QtWidgets.QGridLayout(page)
        self.tactile_images: dict[str, pg.ImageItem] = {}
        self.tactile_curves: dict[str, pg.PlotDataItem] = {}
        self.tactile_history = {finger: deque([0.0], maxlen=100) for finger in FINGERS}
        for col, finger in enumerate(FINGERS):
            group = QtWidgets.QGroupBox(finger)
            group_layout = QtWidgets.QVBoxLayout(group)
            heatmap = pg.PlotWidget()
            image = pg.ImageItem(np.zeros((12, 6), dtype=np.float32))
            heatmap.addItem(image)
            heatmap.setAspectLocked(False)
            waveform = pg.PlotWidget()
            curve = waveform.plot([], [], pen=pg.mkPen(pg.intColor(col, 5), width=2))
            group_layout.addWidget(heatmap)
            group_layout.addWidget(waveform)
            layout.addWidget(group, 0, col)
            self.tactile_images[finger] = image
            self.tactile_curves[finger] = curve
        self.palm_status = QtWidgets.QLabel("无掌心压力数据（官方 L20 SDK 当前未提供）")
        self.palm_status.setEnabled(False)
        layout.addWidget(self.palm_status, 1, 0, 1, 5)
        self.tabs.addTab(page, "触觉传感")

    def _build_trajectory_tab(self) -> None:
        page = QtWidgets.QWidget()
        layout = QtWidgets.QGridLayout(page)
        groups = ((0, 1, 2, 3, 4), (5, 6, 7, 8, 9), (10, 11, 12, 13, 14), (15, 16, 17, 18, 19))
        self.trajectory_curves: dict[int, pg.PlotDataItem] = {}
        self.trajectory_history = {slot: deque(maxlen=300) for slot in range(20)}
        self.trajectory_times: deque[float] = deque(maxlen=300)
        for row, slots in enumerate(groups):
            plot = pg.PlotWidget()
            plot.setYRange(0, 255)
            plot.showGrid(x=True, y=True, alpha=0.25)
            for color, slot in enumerate(slots):
                self.trajectory_curves[slot] = plot.plot(
                    [], [], pen=pg.mkPen(pg.intColor(color, 5)), symbol="o", symbolSize=3
                )
            layout.addWidget(plot, row, 0)
        self.tabs.addTab(page, "原始轨迹")

    def _build_diagnostics_tab(self, state: DashboardState) -> None:
        page = QtWidgets.QWidget()
        layout = QtWidgets.QVBoxLayout(page)
        self.diagnostics = QtWidgets.QLabel(
            f"映射: {state.mapping_profile}\n输入: manual\n武装: 否\n保持: 否\n急停: 否"
        )
        layout.addWidget(self.diagnostics)
        for text, event in (("武装遥操", SafetyEvent.ARM), ("急停", SafetyEvent.ESTOP), ("复位急停", SafetyEvent.RESET_ESTOP), ("保持", SafetyEvent.HOLD)):
            button = QtWidgets.QPushButton(text)
            button.clicked.connect(lambda _checked=False, item=event: self.queues.events.put(item))
            layout.addWidget(button)
        layout.addStretch(1)
        self.tabs.addTab(page, "遥操作与诊断")

    def _build_camera_tab(self) -> None:
        page = QtWidgets.QWidget()
        self.camera_layout = QtWidgets.QVBoxLayout(page)
        self.camera_control_bar = QtWidgets.QWidget()
        control_layout = QtWidgets.QHBoxLayout(self.camera_control_bar)
        control_layout.setContentsMargins(0, 0, 0, 0)
        self.camera_control_status = QtWidgets.QLabel("DISARMED / 等待有效手势")
        self.camera_control_status.setStyleSheet(
            "background:#8b1a1a;color:white;font-weight:bold;padding:8px"
        )
        self.camera_arm_button = QtWidgets.QPushButton("武装摄像头遥操")
        self.camera_arm_button.clicked.connect(
            lambda _checked=False: self.queues.events.put(SafetyEvent.ARM)
        )
        control_layout.addWidget(self.camera_control_status, 1)
        control_layout.addWidget(self.camera_arm_button)
        self.camera_image = QtWidgets.QLabel("等待摄像头数据")
        self.camera_image.setAlignment(QtCore.Qt.AlignCenter)
        self.camera_image.setMinimumSize(640, 360)
        self.camera_status = QtWidgets.QLabel("CAMERA IDLE / WSL NOT READY / DISARMED")
        self.camera_status.setWordWrap(True)
        self.camera_layout.addWidget(self.camera_control_bar)
        self.camera_layout.addWidget(self.camera_image, 1)
        self.camera_layout.addWidget(self.camera_status)
        self.tabs.addTab(page, "摄像头遥操")

    def _slider_changed(self, slot: int, value: int) -> None:
        self.reducer.slider_event(slot, value)
        self.joint_values[slot].setText(str(value))
        self.control_timer.start()

    def _publish_manual_frame(self) -> None:
        values = [slider.value() for slider in self.joint_sliders]
        for slot in range(11, 15):
            values[slot] = 255
        command = self.reducer.state.command.from_values(values)
        self.reducer.state = replace(self.reducer.state, command=command)
        publish_latest(self.queues.control, command)

    def update_tactile(self, frame: TactileFrame) -> None:
        self.reducer.apply_tactile(frame)
        for finger in FINGERS:
            matrix = frame.matrices[finger]
            self.tactile_images[finger].setImage(display_matrix(matrix), autoLevels=True)
            history = self.tactile_history[finger]
            history.append(float(matrix.sum()))
            self.tactile_curves[finger].setData(tuple(history))

    def update_trajectory(self, timestamp: float, command: tuple[float, ...]) -> None:
        self.trajectory_times.append(timestamp)
        for slot, value in enumerate(command):
            self.trajectory_history[slot].append(value)
            self.trajectory_curves[slot].setData(tuple(self.trajectory_times), tuple(self.trajectory_history[slot]))

    def update_camera(self, frame: CameraDisplayFrame) -> None:
        _update_camera_widgets(frame, self.camera_image, self.camera_status)
        if self.preview_window is not None:
            self.preview_window.update_camera(frame)

    def update_control_state(self, snapshot: RuntimeSnapshot) -> None:
        _update_control_status(self.camera_control_status, snapshot)
        self.diagnostics.setText(
            f"映射: {self.reducer.state.mapping_profile}\n"
            f"输入: {snapshot.input_mode}\n"
            f"武装: {'是' if snapshot.armed else '否'}\n"
            f"保持: {'是' if snapshot.hold else '否'}\n"
            f"急停: {'是' if snapshot.estopped else '否'}"
        )
        if self.preview_window is not None:
            self.preview_window.update_control_state(snapshot)

    def closeEvent(self, event: QtGui.QCloseEvent) -> None:
        if self.preview_window is not None:
            self.preview_window.close()
        super().closeEvent(event)

    def _consume_snapshots(self) -> None:
        missing = object()
        latest: object = missing
        while True:
            try:
                latest = self.queues.snapshots.get_nowait()
            except Empty:
                break
        if isinstance(latest, RuntimeSnapshot):
            self.update_control_state(latest)
            self.update_trajectory(latest.timestamp, latest.command.values)
            if isinstance(latest.tactile, TactileFrame):
                self.update_tactile(latest.tactile)
            if isinstance(latest.camera, CameraDisplayFrame):
                self.update_camera(latest.camera)
        elif isinstance(latest, TactileFrame):
            self.update_tactile(latest)
        elif latest is None:
            self.close()
            QtWidgets.QApplication.instance().quit()
            return
        if self.queues.camera is not None:
            camera: object = missing
            while True:
                try:
                    camera = self.queues.camera.get_nowait()
                except Empty:
                    break
            if isinstance(camera, CameraDisplayFrame):
                self.update_camera(camera)


def run_dashboard(queues: DashboardQueues, state: DashboardState) -> int:
    app = QtWidgets.QApplication.instance() or QtWidgets.QApplication([])
    window = ControlStationWindow(queues, state)
    window.show()
    return int(app.exec_())
