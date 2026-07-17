"""PyQt control station for official L20 simulation and sensors."""

from __future__ import annotations

from collections import deque
from dataclasses import dataclass, replace
import math
from queue import Empty, Full
from typing import Any

import numpy as np
from PyQt5 import QtCore, QtGui, QtWidgets
import pyqtgraph as pg

from .dashboard_model import DashboardReducer, DashboardState
from .camera_frames import CameraDisplayFrame
from .frames import RuntimeSnapshot, SafetyEvent
from .pico_frames import PicoFeedback
from .protocol import SDK_URDF_JOINT_TO_SLOT
from .springvr_frames import SpringVrAction, SpringVrFeedback
from .springvr_protocol import BONE_NAMES, hand_bone_indices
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


def springvr_arm_ready(
    input_mode: str, feedback: SpringVrFeedback | None
) -> bool:
    """Return the single UI admission decision used by every ARM button."""

    if input_mode != "springvr":
        return True
    if feedback is None:
        return False
    direct_mode = feedback.mapping_mode == "direct"
    required = (
        {"sdk", "usb", "miiglove", "udp", "protocol", "mapping", "joint_data"}
        if direct_mode
        else {"sdk", "usb", "miiglove", "udp", "protocol", "calibration", "motion"}
    )
    checks = feedback.integrity_checks
    return (
        bool(checks)
        and {name for name, _ok, _detail in checks} == required
        and all(ok for _name, ok, _detail in checks)
        and not feedback.health.stale
        and (feedback.mapping_ready if direct_mode else feedback.calibration_ready)
        and (direct_mode or feedback.health.complete)
    )


def pico_arm_ready(input_mode: str, feedback: PicoFeedback | None) -> bool:
    """Return whether immutable PICO diagnostics admit a manual ARM request."""

    if input_mode != "pico":
        return True
    if feedback is None:
        return False
    required = {"udp", "source", "hand", "tracking", "mapping"}
    checks = feedback.integrity_checks
    frame = feedback.frame
    return (
        feedback.ready
        and len(checks) == len(required)
        and {name for name, _ok, _detail in checks} == required
        and all(ok for _name, ok, _detail in checks)
        and feedback.health.tracked
        and not feedback.health.stale
        and feedback.health.frame_age_ms is not None
        and frame is not None
        and frame.tracked
        and frame.hand == feedback.selected_hand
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


class SafetyControlWindow(QtWidgets.QMainWindow):
    """Always-available safety controls and compact SpringVR telemetry."""

    def __init__(self, queues: DashboardQueues, state: DashboardState) -> None:
        super().__init__()
        self.queues = queues
        self.input_mode = state.input_mode
        self.hand = state.hand
        self._allow_close = False
        self._estopped = False
        self._springvr_feedback: SpringVrFeedback | None = None
        self._pico_feedback: PicoFeedback | None = None
        self.setWindowTitle(f"L20 遥操安全控制 - {state.hand}")
        self.resize(520, 520)
        self.setWindowFlag(QtCore.Qt.WindowStaysOnTopHint, True)
        central = QtWidgets.QWidget()
        layout = QtWidgets.QVBoxLayout(central)
        self.control_status = QtWidgets.QLabel("DISARMED / 等待有效手势")
        self.control_status.setAlignment(QtCore.Qt.AlignCenter)
        self.control_status.setStyleSheet(
            "background:#8b1a1a;color:white;font-size:18px;font-weight:bold;padding:12px"
        )
        layout.addWidget(self.control_status)

        grid = QtWidgets.QGridLayout()
        controls = (
            ("ARM / 武装", "arm_button", SafetyEvent.ARM, 0, 0),
            ("HOLD / 保持", "hold_button", SafetyEvent.HOLD, 0, 1),
            ("继续", "resume_button", SafetyEvent.RESUME, 1, 0),
            ("DISARM / 解除武装", "disarm_button", SafetyEvent.DISARM, 1, 1),
            ("急停", "estop_button", SafetyEvent.ESTOP, 2, 0),
            ("复位急停", "reset_estop_button", SafetyEvent.RESET_ESTOP, 2, 1),
        )
        for text, attribute, event, row, column in controls:
            button = QtWidgets.QPushButton(text)
            button.setMinimumHeight(44)
            button.clicked.connect(
                lambda _checked=False, item=event: self.queues.events.put(item)
            )
            setattr(self, attribute, button)
            grid.addWidget(button, row, column)
        self.estop_button.setStyleSheet(
            "background:#b00000;color:white;font-size:17px;font-weight:bold"
        )
        self.arm_button.setEnabled(state.input_mode not in {"springvr", "pico"})
        layout.addLayout(grid)

        self.stream_status = QtWidgets.QLabel(
            f"输入={state.input_mode} | 手={state.hand} | device=--\n"
            "FPS=-- | age=-- ms | 看门狗=等待数据"
        )
        self.integrity_status = QtWidgets.QLabel("完整性: 0/0 未通过")
        self.mapping_status = QtWidgets.QLabel("零位=-- | 拇指轴=--")
        self.tracking_error = QtWidgets.QLabel("最大跟踪误差 q16: --")
        for label in (
            self.stream_status,
            self.integrity_status,
            self.mapping_status,
            self.tracking_error,
        ):
            label.setWordWrap(True)
            layout.addWidget(label)

        self.topmost_checkbox = QtWidgets.QCheckBox("窗口置顶")
        self.topmost_checkbox.setChecked(True)
        self.topmost_checkbox.toggled.connect(self._set_topmost)
        layout.addWidget(self.topmost_checkbox)
        layout.addStretch(1)
        self.setCentralWidget(central)

    def _set_topmost(self, enabled: bool) -> None:
        self.setWindowFlag(QtCore.Qt.WindowStaysOnTopHint, enabled)
        self.show()

    def update_control_state(self, snapshot: RuntimeSnapshot) -> None:
        _update_control_status(self.control_status, snapshot)
        self._estopped = snapshot.estopped
        self._refresh_arm_enabled()

    def update_springvr(self, feedback: SpringVrFeedback) -> None:
        self._springvr_feedback = feedback
        health = feedback.health
        frame = feedback.frame
        device = "--" if frame is None else str(frame.device_id)
        age = "--" if health.frame_age_ms is None else f"{health.frame_age_ms:.1f}"
        self.stream_status.setText(
            f"输入={self.input_mode} | 手={self.hand} | device={device}\n"
            f"FPS={health.fps:.1f} | age={age} ms | "
            f"看门狗={'超时' if health.stale else '正常'}"
        )
        passed = sum(ok for _name, ok, _detail in feedback.integrity_checks)
        total = len(feedback.integrity_checks)
        self.integrity_status.setText(
            f"完整性: {passed}/{total} {'通过' if total and passed == total else '未通过'}"
        )
        self.mapping_status.setText(
            f"零位={feedback.zero_status or '--'} | "
            f"拇指轴={feedback.thumb_alignment_status or '--'}"
        )
        if feedback.target_q16 and len(feedback.target_q16) == len(feedback.actual_q16):
            maximum = max(
                abs(target - actual)
                for target, actual in zip(
                    feedback.target_q16, feedback.actual_q16, strict=True
                )
            )
            self.tracking_error.setText(f"最大跟踪误差 q16: {maximum:.4f} rad")
        else:
            self.tracking_error.setText("最大跟踪误差 q16: --")
        self._refresh_arm_enabled()

    def update_pico(self, feedback: PicoFeedback) -> None:
        self._pico_feedback = feedback
        health = feedback.health
        frame = feedback.frame
        source = "--" if health.source is None else f"{health.source[0]}:{health.source[1]}"
        age = "--" if health.frame_age_ms is None else f"{health.frame_age_ms:.1f}"
        sequence = "--" if frame is None else str(frame.sequence)
        self.stream_status.setText(
            f"输入={self.input_mode} | 手={self.hand} | source={source}\n"
            f"FPS={health.fps:.1f} | age={age} ms | sequence={sequence} | "
            f"看门狗={'超时' if health.stale else '正常'}"
        )
        passed = sum(ok for _name, ok, _detail in feedback.integrity_checks)
        total = len(feedback.integrity_checks)
        self.integrity_status.setText(
            f"完整性: {passed}/{total} {'通过' if total and passed == total else '未通过'}"
        )
        self.mapping_status.setText(
            f"PICO 映射={'就绪' if feedback.ready else '未就绪'} | "
            f"有效关节={feedback.valid_joint_count}/26"
        )
        if feedback.target_q16 and len(feedback.target_q16) == len(feedback.actual_q16):
            maximum = max(
                abs(target - actual)
                for target, actual in zip(
                    feedback.target_q16, feedback.actual_q16, strict=True
                )
            )
            self.tracking_error.setText(f"最大跟踪误差 q16: {maximum:.4f} rad")
        else:
            self.tracking_error.setText("最大跟踪误差 q16: --")
        self._refresh_arm_enabled()

    def _refresh_arm_enabled(self) -> None:
        self.arm_button.setEnabled(
            not self._estopped
            and springvr_arm_ready(self.input_mode, self._springvr_feedback)
            and pico_arm_ready(self.input_mode, self._pico_feedback)
        )

    def force_close(self) -> None:
        self._allow_close = True
        self.close()

    def closeEvent(self, event: QtGui.QCloseEvent) -> None:
        if self._allow_close:
            event.accept()
        else:
            event.ignore()
            self.hide()


class ControlStationWindow(QtWidgets.QMainWindow):
    def __init__(self, queues: DashboardQueues, state: DashboardState) -> None:
        super().__init__()
        self.queues = queues
        self.reducer = DashboardReducer(state)
        self._last_springvr_feedback: SpringVrFeedback | None = None
        self._last_pico_feedback: PicoFeedback | None = None
        self._pico_armed = False
        self._pico_hold = False
        self._pico_estopped = False
        self._pico_watchdog_stale = True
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
        self._build_springvr_tab(state)
        self._build_pico_tab()
        self.safety_window = SafetyControlWindow(queues, state)
        self.safety_window.show()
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
            if event is SafetyEvent.ARM:
                self.arm_button = button
                self.arm_button.setEnabled(
                    state.input_mode not in {"springvr", "pico"}
                )
        self.show_safety_button = QtWidgets.QPushButton("显示安全控制窗")
        self.show_safety_button.clicked.connect(
            lambda _checked=False: self.safety_window.show()
        )
        layout.addWidget(self.show_safety_button)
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
        self.camera_arm_button.setEnabled(
            self.reducer.state.input_mode not in {"springvr", "pico"}
        )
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

    def _build_springvr_tab(self, state: DashboardState) -> None:
        self.springvr_page = QtWidgets.QWidget()
        page_layout = QtWidgets.QVBoxLayout(self.springvr_page)

        connection_group = QtWidgets.QGroupBox("连接与启动")
        connection_layout = QtWidgets.QVBoxLayout(connection_group)
        self.springvr_connection_status = QtWidgets.QLabel(
            "SDK: 未检查 | USB: 未检查 | Miiglove: 未检查 | UDP: 未检查"
        )
        self.springvr_sdk_status = QtWidgets.QLabel("SDK 指纹: --")
        self.springvr_preflight_message = QtWidgets.QLabel("等待预检")
        self.springvr_preflight_message.setWordWrap(True)
        button_row = QtWidgets.QHBoxLayout()
        self.springvr_launch_button = QtWidgets.QPushButton("启动并检查 Miiglove")
        self.springvr_udp_button = QtWidgets.QPushButton("重新检查 UDP")
        self.springvr_launch_button.clicked.connect(
            lambda _checked=False: self.queues.events.put(SpringVrAction.LAUNCH_CHECK)
        )
        self.springvr_udp_button.clicked.connect(
            lambda _checked=False: self.queues.events.put(SpringVrAction.CHECK_UDP)
        )
        button_row.addWidget(self.springvr_launch_button)
        button_row.addWidget(self.springvr_udp_button)
        connection_layout.addWidget(self.springvr_connection_status)
        connection_layout.addWidget(self.springvr_sdk_status)
        connection_layout.addWidget(self.springvr_preflight_message)
        connection_layout.addLayout(button_row)
        page_layout.addWidget(connection_group)

        self.springvr_direct_group = QtWidgets.QGroupBox("SDK 直映射")
        direct_layout = QtWidgets.QVBoxLayout(self.springvr_direct_group)
        self.springvr_direct_status = QtWidgets.QLabel("SDK 直映射: 等待有效姿态帧")
        self.springvr_direct_status.setWordWrap(True)
        zero_row = QtWidgets.QHBoxLayout()
        self.springvr_open_zero_button = QtWidgets.QPushButton(
            "快速张开同步（约1秒）"
        )
        self.springvr_thumb_button = QtWidgets.QPushButton(
            "拇指对掌确认（约1秒）"
        )
        self.springvr_thumb_button.setEnabled(False)
        self.springvr_reset_zero_button = QtWidgets.QPushButton("恢复 SDK 默认零位")
        self.springvr_open_zero_button.clicked.connect(
            lambda _checked=False: self.queues.events.put(
                SpringVrAction.CAPTURE_OPEN_ZERO
            )
        )
        self.springvr_reset_zero_button.clicked.connect(
            lambda _checked=False: self.queues.events.put(
                SpringVrAction.RESET_DIRECT_ZERO
            )
        )
        zero_row.addWidget(self.springvr_open_zero_button)
        self.springvr_thumb_button.clicked.connect(
            lambda _checked=False: self.queues.events.put(
                SpringVrAction.CAPTURE_THUMB_OPPOSITION
            )
        )
        zero_row.addWidget(self.springvr_thumb_button)
        zero_row.addWidget(self.springvr_reset_zero_button)
        self.springvr_zero_status = QtWidgets.QLabel(
            "零位: SDK 默认 | 可选操作，不需要引导式初始化"
        )
        self.springvr_zero_status.setWordWrap(True)
        self.springvr_thumb_status = QtWidgets.QLabel(
            "拇指轴: 手别默认 | 张开同步后可选确认"
        )
        self.springvr_thumb_status.setWordWrap(True)
        direct_layout.addWidget(self.springvr_direct_status)
        direct_layout.addLayout(zero_row)
        direct_layout.addWidget(self.springvr_zero_status)
        direct_layout.addWidget(self.springvr_thumb_status)

        finger_names = {
            "thumb": "拇指",
            "index": "食指",
            "middle": "中指",
            "ring": "无名指",
            "little": "小指",
        }
        self.springvr_finger_status: dict[str, QtWidgets.QLabel] = {}
        self.springvr_joint_bars: dict[str, QtWidgets.QProgressBar] = {}
        self.springvr_joint_flags: dict[str, QtWidgets.QLabel] = {}
        joints_by_finger = {
            finger: tuple(
                name
                for name in SDK_URDF_JOINT_TO_SLOT
                if name.startswith(f"{finger}_")
            )
            for finger in finger_names
        }
        for finger, title in finger_names.items():
            row = QtWidgets.QHBoxLayout()
            summary = QtWidgets.QLabel(f"{title}: 弯曲 -- | 侧摆 --")
            summary.setMinimumWidth(165)
            self.springvr_finger_status[finger] = summary
            row.addWidget(summary)
            for name in joints_by_finger[finger]:
                joint_box = QtWidgets.QVBoxLayout()
                short_name = name.rsplit("joint", 1)[-1]
                joint_box.addWidget(QtWidgets.QLabel(f"J{short_name}"))
                bar = QtWidgets.QProgressBar()
                bar.setRange(0, 100)
                bar.setValue(0)
                bar.setTextVisible(True)
                bar.setFixedHeight(16)
                bar.setMinimumWidth(72)
                flag = QtWidgets.QLabel("等待")
                flag.setAlignment(QtCore.Qt.AlignCenter)
                self.springvr_joint_bars[name] = bar
                self.springvr_joint_flags[name] = flag
                joint_box.addWidget(bar)
                joint_box.addWidget(flag)
                row.addLayout(joint_box, 1)
            row.addStretch(1)
            direct_layout.addLayout(row)
        page_layout.addWidget(self.springvr_direct_group)

        self.springvr_posture_group = QtWidgets.QGroupBox("原始姿态（高级）")
        self.springvr_posture_group.setCheckable(True)
        posture_layout = QtWidgets.QVBoxLayout(self.springvr_posture_group)
        self.springvr_stream_status = QtWidgets.QLabel(
            "0.0 FPS | age=-- ms | 总帧=0 | 有效=0 | 拒绝=0 | 丢帧=0 | 乱序=0"
        )
        self.springvr_protocol_status = QtWidgets.QLabel("等待有效帧")
        self.springvr_posture_details = QtWidgets.QWidget()
        posture_details_layout = QtWidgets.QVBoxLayout(self.springvr_posture_details)
        posture_details_layout.setContentsMargins(0, 0, 0, 0)
        self.springvr_table = QtWidgets.QTableWidget(48, 8)
        self.springvr_table.setHorizontalHeaderLabels(
            ("索引", "骨骼", "x", "y", "z", "w", "模长", "状态")
        )
        self.springvr_table.verticalHeader().setVisible(False)
        self.springvr_table.setAlternatingRowColors(True)
        self.springvr_table.setSelectionBehavior(QtWidgets.QAbstractItemView.SelectRows)
        selected_bones = set(hand_bone_indices(state.hand))
        selected_background = QtGui.QBrush(QtGui.QColor("#fff3b0"))
        for row, bone_name in enumerate(BONE_NAMES):
            values = (str(row), bone_name, "--", "--", "--", "--", "--", "等待数据")
            for column, value in enumerate(values):
                item = QtWidgets.QTableWidgetItem(value)
                item.setFlags(QtCore.Qt.ItemIsSelectable | QtCore.Qt.ItemIsEnabled)
                if row in selected_bones:
                    item.setBackground(selected_background)
                self.springvr_table.setItem(row, column, item)
        header = self.springvr_table.horizontalHeader()
        header.setSectionResizeMode(0, QtWidgets.QHeaderView.ResizeToContents)
        header.setSectionResizeMode(1, QtWidgets.QHeaderView.ResizeToContents)
        for column in range(2, 8):
            header.setSectionResizeMode(column, QtWidgets.QHeaderView.Stretch)
        position_note = QtWidgets.QLabel(
            "说明：位置仅来自 SDK 的 8 个身体位置字段；手指段位置由方向重建，"
            "并非独立位置传感。"
        )
        position_note.setWordWrap(True)
        posture_layout.addWidget(self.springvr_stream_status)
        posture_details_layout.addWidget(self.springvr_protocol_status)
        posture_details_layout.addWidget(self.springvr_table)
        posture_details_layout.addWidget(position_note)
        posture_layout.addWidget(self.springvr_posture_details)
        self.springvr_posture_group.toggled.connect(
            self.springvr_posture_details.setVisible
        )
        self.springvr_posture_group.toggled.connect(self.springvr_table.setVisible)
        self.springvr_posture_group.setChecked(False)
        self.springvr_posture_details.setVisible(False)
        self.springvr_table.setVisible(False)
        page_layout.addWidget(self.springvr_posture_group, 1)

        self.springvr_mapping_group = QtWidgets.QGroupBox("映射反馈")
        mapping_layout = QtWidgets.QVBoxLayout(self.springvr_mapping_group)
        calibration_buttons = QtWidgets.QHBoxLayout()
        self.springvr_open_button = QtWidgets.QPushButton("张开")
        self.springvr_fist_button = QtWidgets.QPushButton("握拳")
        self.springvr_side_button = QtWidgets.QPushButton("侧摆")
        for button, action in (
            (self.springvr_open_button, SpringVrAction.CAPTURE_OPEN),
            (self.springvr_fist_button, SpringVrAction.CAPTURE_FIST),
            (self.springvr_side_button, SpringVrAction.CAPTURE_SIDE),
        ):
            button.clicked.connect(
                lambda _checked=False, item=action: self.queues.events.put(item)
            )
            calibration_buttons.addWidget(button)
        self.springvr_calibration_status = QtWidgets.QLabel(
            "引导校准: 张开 → 握拳 → 侧摆 | 当前阶段: 未开始 | 未就绪"
        )
        self._springvr_armed = False
        self._springvr_hold = False
        self._springvr_estopped = False
        self._springvr_watchdog_stale = True
        self.springvr_control_status = QtWidgets.QLabel(
            "武装=否 | 保持=否 | 急停=否 | 看门狗=超时"
        )
        self.springvr_raw20_status = QtWidgets.QLabel("raw20: --")
        self.springvr_target_q16_status = QtWidgets.QLabel("target q16: --")
        self.springvr_actual_q16_status = QtWidgets.QLabel("actual q16: --")
        self.springvr_tracking_error_status = QtWidgets.QLabel("tracking error q16: --")
        for label in (
            self.springvr_raw20_status,
            self.springvr_target_q16_status,
            self.springvr_actual_q16_status,
            self.springvr_tracking_error_status,
        ):
            label.setWordWrap(True)
        mapping_layout.addLayout(calibration_buttons)
        mapping_layout.addWidget(self.springvr_calibration_status)
        mapping_layout.addWidget(self.springvr_control_status)
        mapping_layout.addWidget(self.springvr_raw20_status)
        mapping_layout.addWidget(self.springvr_target_q16_status)
        mapping_layout.addWidget(self.springvr_actual_q16_status)
        mapping_layout.addWidget(self.springvr_tracking_error_status)
        page_layout.addWidget(self.springvr_mapping_group)

        integrity_group = QtWidgets.QGroupBox("完整性总览")
        integrity_layout = QtWidgets.QVBoxLayout(integrity_group)
        self.springvr_integrity_status = QtWidgets.QLabel("手套完整性: 0/7 未通过")
        self.springvr_integrity_details = QtWidgets.QLabel(
            "SDK 文件 / USB 接收器 / Miiglove / UDP / 协议帧 / 校准 / 骨节活动"
        )
        self.springvr_integrity_details.setWordWrap(True)
        integrity_layout.addWidget(self.springvr_integrity_status)
        integrity_layout.addWidget(self.springvr_integrity_details)
        page_layout.addWidget(integrity_group)

        scroll = QtWidgets.QScrollArea()
        scroll.setWidgetResizable(True)
        scroll.setWidget(self.springvr_page)
        self.tabs.addTab(scroll, "数据手套")

    def _build_pico_tab(self) -> None:
        self.pico_page = QtWidgets.QWidget()
        page_layout = QtWidgets.QVBoxLayout(self.pico_page)

        connection_group = QtWidgets.QGroupBox("连接与数据流")
        connection_layout = QtWidgets.QVBoxLayout(connection_group)
        self.pico_endpoint_status = QtWidgets.QLabel(
            "本地监听: -- | 已发现头显: --"
        )
        self.pico_stream_status = QtWidgets.QLabel(
            "手=-- | tracking=-- | 0.0 FPS | age=-- ms | sequence=-- | 有效关节=0/26"
        )
        self.pico_counter_status = QtWidgets.QLabel(
            "总帧=0 | 有效=0 | 拒绝=0 | 丢帧=0 | 乱序=0"
        )
        for label in (
            self.pico_endpoint_status,
            self.pico_stream_status,
            self.pico_counter_status,
        ):
            label.setWordWrap(True)
            connection_layout.addWidget(label)
        page_layout.addWidget(connection_group)

        finger_group = QtWidgets.QGroupBox("五指摘要")
        finger_layout = QtWidgets.QGridLayout(finger_group)
        finger_titles = {
            "thumb": "拇指",
            "index": "食指",
            "middle": "中指",
            "ring": "无名指",
            "little": "小指",
        }
        self.pico_finger_status: dict[str, QtWidgets.QLabel] = {}
        for row, (finger, title) in enumerate(finger_titles.items()):
            label = QtWidgets.QLabel(f"{title}: 弯曲 -- | 侧摆/对掌 --")
            self.pico_finger_status[finger] = label
            finger_layout.addWidget(label, row, 0)
        page_layout.addWidget(finger_group)

        mapping_group = QtWidgets.QGroupBox("q16 映射")
        mapping_layout = QtWidgets.QVBoxLayout(mapping_group)
        self.pico_target_q16_status = QtWidgets.QLabel("target q16: --")
        self.pico_actual_q16_status = QtWidgets.QLabel("actual q16: --")
        self.pico_tracking_error_status = QtWidgets.QLabel(
            "最大跟踪误差 q16: --"
        )
        self.pico_mapping_status = QtWidgets.QLabel(
            "关节映射: 等待数据 | 死区=-- | 限位=--"
        )
        for label in (
            self.pico_target_q16_status,
            self.pico_actual_q16_status,
            self.pico_tracking_error_status,
            self.pico_mapping_status,
        ):
            label.setWordWrap(True)
            mapping_layout.addWidget(label)
        page_layout.addWidget(mapping_group)

        integrity_group = QtWidgets.QGroupBox("安全与完整性")
        integrity_layout = QtWidgets.QVBoxLayout(integrity_group)
        self.pico_control_status = QtWidgets.QLabel(
            "武装=否 | 保持=否 | 急停=否 | 看门狗=超时"
        )
        self.pico_integrity_status = QtWidgets.QLabel("PICO 完整性: 0/5 未通过")
        self.pico_integrity_details = QtWidgets.QLabel(
            "UDP 监听 / 头显来源 / 选定手 / 手部追踪 / 关节映射"
        )
        self.pico_next_step = QtWidgets.QLabel(
            "下一步：启动 PICO 头显桥接应用并保持在同一局域网。"
        )
        for label in (
            self.pico_control_status,
            self.pico_integrity_status,
            self.pico_integrity_details,
            self.pico_next_step,
        ):
            label.setWordWrap(True)
            integrity_layout.addWidget(label)
        page_layout.addWidget(integrity_group)
        page_layout.addStretch(1)

        scroll = QtWidgets.QScrollArea()
        scroll.setWidgetResizable(True)
        scroll.setWidget(self.pico_page)
        self.tabs.addTab(scroll, "PICO 头显")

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

    def update_springvr(self, feedback: SpringVrFeedback) -> None:
        self._last_springvr_feedback = feedback
        preflight = feedback.preflight

        def passed(value: bool) -> str:
            return "通过" if value else "未通过"

        self.springvr_connection_status.setText(
            f"SDK: {passed(preflight.sdk_ok)} | USB: {passed(preflight.usb_ok)} | "
            f"Miiglove: {passed(preflight.miiglove_running or preflight.launched)} | "
            f"本地监听: {'已绑定' if preflight.udp_bound else '未绑定'} | "
            f"驱动: {preflight.driver or '--'}"
        )
        self.springvr_sdk_status.setText(
            f"SDK 指纹: {preflight.sdk_fingerprint or '--'}"
        )
        self.springvr_preflight_message.setText(preflight.message or "--")

        health = feedback.health
        age = "--" if health.frame_age_ms is None else f"{health.frame_age_ms:.1f}"
        self.springvr_stream_status.setText(
            f"{health.fps:.1f} FPS | age={age} ms | 总帧={health.total} | "
            f"有效={health.valid} | 拒绝={health.rejected} | 丢帧={health.dropped} | "
            f"乱序={health.out_of_order} | 四元数错误={health.quaternion_errors} | "
            f"stale={'是' if health.stale else '否'} | "
            f"错误={health.last_error or '--'}"
        )

        frame = feedback.frame
        if frame is None:
            self.springvr_protocol_status.setText(
                f"等待有效帧 | device=-- | hand={self.reducer.state.hand} | "
                "command=-- | coordinate=-- | 请在 Miiglove 的“设置 → UDP”中开启输出，"
                "并匹配端口：SDK=7652、CUSTOM=7654、广播=7655"
            )
        else:
            self.springvr_protocol_status.setText(
                f"device={frame.device_id} | hand={self.reducer.state.hand} | "
                f"command={frame.command} | "
                f"coordinate={frame.coordinate_space} | counter={frame.counter}"
            )
        selected_bones = set(hand_bone_indices(self.reducer.state.hand))
        for row in range(48):
            quaternion = (
                frame.rotations[row]
                if frame is not None and row < len(frame.rotations)
                else None
            )
            if quaternion is None or len(quaternion) != 4 or not all(
                math.isfinite(value) for value in quaternion
            ):
                values = ("--", "--", "--", "--")
                norm_text = "--"
                status = "等待数据" if quaternion is None else "四元数异常"
            else:
                values = tuple(f"{value:.6f}" for value in quaternion)
                norm = (
                    frame.raw_rotation_norms[row]
                    if row < len(frame.raw_rotation_norms)
                    else math.sqrt(sum(value * value for value in quaternion))
                )
                norm_text = f"{norm:.4f}"
                status = "正常" if 0.5 <= norm <= 1.5 else "四元数异常"
                if row in selected_bones:
                    motion = (
                        health.motion_ranges[row]
                        if row < len(health.motion_ranges)
                        else 0.0
                    )
                    bone_confirmed = (
                        health.motion_confirmed[row]
                        if row < len(health.motion_confirmed)
                        else health.complete
                    )
                    activity = "活动已验证" if bone_confirmed else "活动待验证"
                    status = f"{status} / {activity} Δ={motion:.4f}"
            for column, value in enumerate(values, start=2):
                self.springvr_table.item(row, column).setText(value)
            self.springvr_table.item(row, 6).setText(norm_text)
            self.springvr_table.item(row, 7).setText(status)

        direct_mode = feedback.mapping_mode == "direct"
        self.springvr_direct_group.setVisible(direct_mode)
        self.springvr_mapping_group.setVisible(not direct_mode)
        self.springvr_direct_status.setText(
            f"SDK 直映射: {'就绪' if feedback.mapping_ready else '未就绪'} | "
            f"{feedback.mapping_message or '--'}"
        )
        zero_names = {
            "sdk_default": "SDK 默认",
            "session_open_zero": "会话张开零位",
            "capturing": "正在采集张开零位",
        }
        self.springvr_zero_status.setText(
            f"零位: {zero_names.get(feedback.zero_status, feedback.zero_status or '--')}"
            f" | {feedback.zero_message or '可选操作，不需要引导式初始化'}"
        )
        self.springvr_open_zero_button.setEnabled(
            direct_mode and feedback.zero_status != "capturing"
        )
        self.springvr_reset_zero_button.setEnabled(direct_mode)
        thumb_names = {
            "hand_default": "手别默认",
            "session_thumb_opposition": "会话对掌轴",
            "capturing": "正在采集最终对掌姿势",
        }
        self.springvr_thumb_status.setText(
            "拇指轴: "
            f"{thumb_names.get(feedback.thumb_alignment_status, feedback.thumb_alignment_status or '--')}"
            f" | {feedback.thumb_alignment_message or '张开同步后可选确认'}"
        )
        self.springvr_thumb_button.setEnabled(
            direct_mode
            and feedback.zero_status == "session_open_zero"
            and feedback.thumb_alignment_status != "capturing"
        )
        finger_keys = ("thumb", "index", "middle", "ring", "little")
        finger_titles = ("拇指", "食指", "中指", "无名指", "小指")
        for index, (finger, title) in enumerate(zip(finger_keys, finger_titles)):
            flexion = (
                feedback.finger_flexion[index]
                if index < len(feedback.finger_flexion)
                else None
            )
            lateral = (
                feedback.lateral[index] if index < len(feedback.lateral) else None
            )
            flexion_text = "--" if flexion is None else f"{flexion * 100:.0f}%"
            lateral_text = "--" if lateral is None else f"{lateral * 100:+.0f}%"
            self.springvr_finger_status[finger].setText(
                f"{title}: 弯曲 {flexion_text} | 侧摆 {lateral_text}"
            )
        metrics = {item.name: item for item in feedback.joint_metrics}
        for name, bar in self.springvr_joint_bars.items():
            metric = metrics.get(name)
            if metric is None:
                bar.setValue(0)
                self.springvr_joint_flags[name].setText("等待")
                continue
            bar.setValue(round(metric.normalized * 100))
            flags = []
            if metric.deadzone:
                flags.append("死区")
            if metric.saturated:
                flags.append("限位")
            self.springvr_joint_flags[name].setText(" / ".join(flags) or "正常")

        stage = feedback.calibration_stage or "未开始"
        self.springvr_calibration_status.setText(
            f"引导校准: 张开 → 握拳 → 侧摆 | 当前阶段: {stage} | "
            f"{'就绪' if feedback.calibration_ready else '未就绪'}"
        )
        self._springvr_watchdog_stale = health.stale
        self._refresh_springvr_control_status()
        raw20 = ", ".join(f"{value:.1f}" for value in feedback.command.values)
        target = ", ".join(f"{value:.4f}" for value in feedback.target_q16)
        actual = ", ".join(f"{value:.4f}" for value in feedback.actual_q16)
        self.springvr_raw20_status.setText(f"raw20: [{raw20}]" if raw20 else "raw20: --")
        self.springvr_target_q16_status.setText(
            f"target q16: [{target}]" if target else "target q16: --"
        )
        self.springvr_actual_q16_status.setText(
            f"actual q16: [{actual}]" if actual else "actual q16: --"
        )
        if feedback.target_q16 and len(feedback.target_q16) == len(feedback.actual_q16):
            error = ", ".join(
                f"{abs(target_value - actual_value):.4f}"
                for target_value, actual_value in zip(
                    feedback.target_q16, feedback.actual_q16
                )
            )
            self.springvr_tracking_error_status.setText(f"tracking error q16: [{error}]")
        else:
            self.springvr_tracking_error_status.setText("tracking error q16: --")

        check_names = {
            "sdk": "SDK 文件",
            "usb": "USB 接收器",
            "miiglove": "Miiglove",
            "udp": "本地监听",
            "protocol": "协议帧",
            "calibration": "校准",
            "motion": "骨节活动",
            "mapping": "SDK 直映射",
            "joint_data": "16 路关节数据",
        }
        checks = feedback.integrity_checks
        passed_count = sum(ok for _name, ok, _detail in checks)
        all_passed = bool(checks) and passed_count == len(checks)
        self.springvr_integrity_status.setText(
            f"手套完整性: {passed_count}/{len(checks)} "
            f"{'通过' if all_passed else '未通过'}"
        )
        self.springvr_integrity_details.setText(
            "\n".join(
                f"{'✓' if ok else '✗'} {check_names.get(name, name)}: "
                f"{'通过' if ok else '未通过'}{f' — {detail}' if detail else ''}"
                for name, ok, detail in checks
            )
            or "无完整性数据"
        )
        springvr_arm_enabled = springvr_arm_ready(
            self.reducer.state.input_mode, feedback
        )
        self.arm_button.setEnabled(springvr_arm_enabled and not self._springvr_estopped)
        self.camera_arm_button.setEnabled(
            springvr_arm_enabled and not self._springvr_estopped
        )
        self.safety_window.update_springvr(feedback)

    def update_pico(self, feedback: PicoFeedback) -> None:
        self._last_pico_feedback = feedback
        health = feedback.health
        frame = feedback.frame
        listen = f"{feedback.listen_address[0]}:{feedback.listen_address[1]}"
        source = (
            "--"
            if health.source is None
            else f"{health.source[0]}:{health.source[1]}"
        )
        self.pico_endpoint_status.setText(
            f"本地监听: {listen} | 已发现头显: {source}"
        )
        age = "--" if health.frame_age_ms is None else f"{health.frame_age_ms:.1f}"
        sequence = "--" if health.last_sequence is None else str(health.last_sequence)
        self.pico_stream_status.setText(
            f"手={feedback.selected_hand} | "
            f"tracking={'是' if health.tracked else '否'} | {health.fps:.1f} FPS | "
            f"age={age} ms | sequence={sequence} | "
            f"有效关节={feedback.valid_joint_count}/26"
        )
        self.pico_counter_status.setText(
            f"总帧={health.total} | 有效={health.valid} | 拒绝={health.rejected} | "
            f"丢帧={health.dropped} | 乱序={health.out_of_order} | "
            f"错误={health.last_error or '--'}"
        )

        finger_keys = ("thumb", "index", "middle", "ring", "little")
        finger_titles = ("拇指", "食指", "中指", "无名指", "小指")
        for index, (finger, title) in enumerate(zip(finger_keys, finger_titles)):
            flexion = (
                feedback.finger_flexion[index]
                if index < len(feedback.finger_flexion)
                else None
            )
            lateral = (
                feedback.lateral[index] if index < len(feedback.lateral) else None
            )
            flexion_text = "--" if flexion is None else f"{flexion * 100:.0f}%"
            lateral_text = "--" if lateral is None else f"{lateral * 100:+.0f}%"
            self.pico_finger_status[finger].setText(
                f"{title}: 弯曲 {flexion_text} | 侧摆/对掌 {lateral_text}"
            )

        target = ", ".join(f"{value:.4f}" for value in feedback.target_q16)
        actual = ", ".join(f"{value:.4f}" for value in feedback.actual_q16)
        self.pico_target_q16_status.setText(
            f"target q16: [{target}]" if target else "target q16: --"
        )
        self.pico_actual_q16_status.setText(
            f"actual q16: [{actual}]" if actual else "actual q16: --"
        )
        if feedback.target_q16 and len(feedback.target_q16) == len(feedback.actual_q16):
            maximum = max(
                abs(target_value - actual_value)
                for target_value, actual_value in zip(
                    feedback.target_q16, feedback.actual_q16, strict=True
                )
            )
            self.pico_tracking_error_status.setText(
                f"最大跟踪误差 q16: {maximum:.4f} rad"
            )
        else:
            self.pico_tracking_error_status.setText("最大跟踪误差 q16: --")
        deadzones = tuple(
            metric.name for metric in feedback.joint_metrics if metric.deadzone
        )
        saturated = tuple(
            metric.name for metric in feedback.joint_metrics if metric.saturated
        )
        self.pico_mapping_status.setText(
            f"关节映射: {len(feedback.joint_metrics)}/16 | "
            f"死区={', '.join(deadzones) or '无'} | "
            f"关节限位={', '.join(saturated) or '无'}"
        )

        checks = feedback.integrity_checks
        passed_count = sum(ok for _name, ok, _detail in checks)
        all_passed = bool(checks) and passed_count == len(checks)
        self.pico_integrity_status.setText(
            f"PICO 完整性: {passed_count}/{len(checks)} "
            f"{'通过' if all_passed else '未通过'}"
        )
        check_names = {
            "udp": "UDP 监听",
            "source": "头显来源",
            "hand": "选定手",
            "tracking": "手部追踪",
            "mapping": "关节映射",
        }
        self.pico_integrity_details.setText(
            "\n".join(
                f"{'✓' if ok else '✗'} {check_names.get(name, name)}: "
                f"{'通过' if ok else '未通过'}{f' — {detail}' if detail else ''}"
                for name, ok, detail in checks
            )
            or "无完整性数据"
        )
        wrong_hand_error = "does not match selected hand" in health.last_error.lower()
        if wrong_hand_error:
            next_step = (
                f"下一步：收到的手与当前 --hand {feedback.selected_hand} 不匹配；"
                f"请追踪 {feedback.selected_hand} 手，或重新选择 --hand。"
            )
        elif feedback.ready:
            if saturated:
                next_step = (
                    "下一步：追踪已就绪，但映射触及关节限位；请减小手势幅度后再观察仿真。"
                )
            else:
                next_step = "下一步：PICO 手部追踪已就绪，可以 ARM 并观察仿真动作。"
        elif frame is None or health.source is None:
            next_step = (
                "下一步：确认头显与主机在同一局域网，并启动 PICO 头显桥接应用。"
            )
        elif frame.hand != feedback.selected_hand:
            next_step = (
                f"下一步：当前命令为 --hand {feedback.selected_hand}，但收到 {frame.hand} 手；"
                f"请追踪 {feedback.selected_hand} 手，"
                f"或改用 --hand {frame.hand}。"
            )
        elif not health.tracked:
            next_step = (
                f"下一步：{feedback.selected_hand} 手追踪已丢失；请将手移回头显视野。"
            )
        elif health.stale:
            next_step = (
                "下一步：PICO 数据已超时；请检查局域网、头显应用和 UDP 端口。"
            )
        else:
            next_step = (
                f"下一步：PICO 尚未就绪；请按完整性失败项排查。"
                f" 状态={feedback.status_message or '--'}"
            )
        self.pico_next_step.setText(next_step)

        self._pico_watchdog_stale = health.stale
        self._refresh_pico_control_status()
        arm_enabled = (
            not self._pico_estopped
            and springvr_arm_ready(
                self.reducer.state.input_mode, self._last_springvr_feedback
            )
            and pico_arm_ready(self.reducer.state.input_mode, feedback)
        )
        self.arm_button.setEnabled(arm_enabled)
        self.camera_arm_button.setEnabled(arm_enabled)
        self.safety_window.update_pico(feedback)

    def _refresh_pico_control_status(self) -> None:
        self.pico_control_status.setText(
            f"武装={'是' if self._pico_armed else '否'} | "
            f"保持={'是' if self._pico_hold else '否'} | "
            f"急停={'是' if self._pico_estopped else '否'} | "
            f"看门狗={'超时' if self._pico_watchdog_stale else '正常'}"
        )

    def _refresh_springvr_control_status(self) -> None:
        self.springvr_control_status.setText(
            f"武装={'是' if self._springvr_armed else '否'} | "
            f"保持={'是' if self._springvr_hold else '否'} | "
            f"急停={'是' if self._springvr_estopped else '否'} | "
            f"看门狗={'超时' if self._springvr_watchdog_stale else '正常'}"
        )

    def update_control_state(self, snapshot: RuntimeSnapshot) -> None:
        _update_control_status(self.camera_control_status, snapshot)
        self._springvr_armed = snapshot.armed
        self._springvr_hold = snapshot.hold
        self._springvr_estopped = snapshot.estopped
        self._pico_armed = snapshot.armed
        self._pico_hold = snapshot.hold
        self._pico_estopped = snapshot.estopped
        arm_enabled = (
            not snapshot.estopped
            and springvr_arm_ready(
                self.reducer.state.input_mode, self._last_springvr_feedback
            )
            and pico_arm_ready(
                self.reducer.state.input_mode, self._last_pico_feedback
            )
        )
        self.arm_button.setEnabled(arm_enabled)
        self.camera_arm_button.setEnabled(arm_enabled)
        self._refresh_springvr_control_status()
        self._refresh_pico_control_status()
        self.diagnostics.setText(
            f"映射: {self.reducer.state.mapping_profile}\n"
            f"输入: {snapshot.input_mode}\n"
            f"武装: {'是' if snapshot.armed else '否'}\n"
            f"保持: {'是' if snapshot.hold else '否'}\n"
            f"急停: {'是' if snapshot.estopped else '否'}"
        )
        if self.preview_window is not None:
            self.preview_window.update_control_state(snapshot)
        self.safety_window.update_control_state(snapshot)

    def closeEvent(self, event: QtGui.QCloseEvent) -> None:
        if self.preview_window is not None:
            self.preview_window.close()
        self.safety_window.force_close()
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
            if isinstance(latest.springvr, SpringVrFeedback):
                self.update_springvr(latest.springvr)
            if isinstance(latest.pico, PicoFeedback):
                self.update_pico(latest.pico)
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
