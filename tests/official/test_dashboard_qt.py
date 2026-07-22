from __future__ import annotations

from dataclasses import replace
import os
from queue import Queue

import numpy as np
import pytest

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")

from PyQt5 import QtCore, QtWidgets

from l20_official.dashboard import (
    ControlStationWindow,
    DashboardQueues,
    SafetyControlWindow,
    springvr_arm_ready,
)
from l20_official.dashboard_model import DashboardState
from l20_official.camera_frames import CameraDiagnostics, CameraDisplayFrame
from l20_official.frames import RuntimeSnapshot, SafetyEvent
from l20_official.pico_frames import PicoFeedback, PicoHealth, PicoJointMetric
from l20_official.pico_protocol import PicoHandFrame
from l20_official.protocol import OfficialCommand20, SDK_URDF_JOINT_TO_SLOT
from l20_official.springvr_frames import (
    SpringVrAction,
    SpringVrFeedback,
    SpringVrJointMetric,
    SpringVrPreflight,
)
from l20_official.springvr_health import SpringVrHealthSnapshot
from l20_official.springvr_protocol import SpringVrFrame, hand_bone_indices


def app() -> QtWidgets.QApplication:
    return QtWidgets.QApplication.instance() or QtWidgets.QApplication([])


def queues() -> DashboardQueues:
    return DashboardQueues(Queue(maxsize=1), Queue(), Queue(maxsize=1), Queue(maxsize=1))


def springvr_feedback(
    *,
    frame: SpringVrFrame | None = None,
    age_ms: float | None = 10.0,
    complete: bool = True,
    stale: bool = False,
    calibration_ready: bool = True,
    checks: tuple[tuple[str, bool, str], ...] | None = None,
    target_q16: tuple[float, ...] = tuple(float(index) for index in range(16)),
    actual_q16: tuple[float, ...] = tuple(float(index) + 0.25 for index in range(16)),
) -> SpringVrFeedback:
    if frame is None and age_ms is not None:
        frame = SpringVrFrame(
            1.0,
            2,
            1,
            0,
            "local",
            ((0.0, 0.0, 0.0),) * 8,
            (0.0,) * 53,
            ((0.0, 0.0, 0.0, 1.0),) * 48,
            42,
        )
    preflight = SpringVrPreflight(
        True, True, "libusb0", True, False, True, "ready", "abc123"
    )
    health = SpringVrHealthSnapshot(
        30.0,
        age_ms,
        120,
        118,
        2,
        3,
        1,
        stale,
        complete,
        42,
        (0.03,) * 48,
        "",
    )
    integrity = checks or (
        ("sdk", True, ""),
        ("usb", True, ""),
        ("miiglove", True, ""),
        ("udp", True, ""),
        ("protocol", True, ""),
        ("calibration", True, ""),
        ("motion", True, ""),
    )
    return SpringVrFeedback(
        preflight,
        frame,
        health,
        "side",
        calibration_ready,
        OfficialCommand20.from_values(range(20)),
        target_q16,
        actual_q16,
        integrity,
    )


def pico_feedback(
    *,
    frame_hand: str | None = "right",
    tracked: bool = True,
    stale: bool = False,
    ready: bool = True,
    source: tuple[str, int] | None = ("10.0.0.8", 53120),
    checks: tuple[tuple[str, bool, str], ...] | None = None,
    saturated_joint: str | None = None,
    last_error: str = "",
) -> PicoFeedback:
    frame = None
    if frame_hand is not None:
        frame = PicoHandFrame(
            sequence=42,
            hand=frame_hand,
            tracked=tracked,
            source_time_us=123_456,
            joint_mask=(1 << 26) - 1 if tracked else 0,
            positions=((0.0, 0.0, 0.0),) * 26,
            received_at=1.0,
            source=source or ("10.0.0.8", 53120),
        )
    health = PicoHealth(
        total=125,
        valid=120,
        rejected=5,
        dropped=3,
        out_of_order=2,
        fps=60.0,
        frame_age_ms=12.5 if frame is not None else None,
        stale=stale,
        tracked=tracked and frame is not None,
        last_sequence=42 if frame is not None else None,
        last_error=last_error,
        source=source,
    )
    integrity = checks or tuple(
        (name, True, "")
        for name in ("udp", "source", "hand", "tracking", "mapping")
    )
    metrics = tuple(
        PicoJointMetric(
            name,
            (index + 1) / 16.0,
            index == 0,
            name == saturated_joint,
        )
        for index, name in enumerate(SDK_URDF_JOINT_TO_SLOT)
    )
    return PicoFeedback(
        selected_hand="right",
        listen_address=("0.0.0.0", 15030),
        frame=frame,
        health=health,
        command=OfficialCommand20.from_values(range(20)),
        target_q16=tuple(float(index) for index in range(16)),
        actual_q16=tuple(float(index) + 0.25 for index in range(16)),
        valid_joint_count=26 if tracked and frame is not None else 0,
        ready=ready,
        status_message="PICO hand tracking ready" if ready else "not ready",
        integrity_checks=integrity,
        joint_metrics=metrics,
        finger_flexion=(0.1, 0.2, 0.3, 0.4, 0.5),
        lateral=(-0.5, -0.25, 0.0, 0.25, 0.5),
    )


def test_dashboard_has_seven_tabs_twenty_sliders_and_48_quaternion_rows() -> None:
    application = app()
    window = ControlStationWindow(queues(), DashboardState.initial("right"))
    assert [window.tabs.tabText(i) for i in range(window.tabs.count())] == [
        "关节控制", "触觉传感", "原始轨迹", "遥操作与诊断", "摄像头遥操", "数据手套",
        "PICO 头显",
    ]
    assert len(window.joint_sliders) == 20
    assert all(not window.joint_sliders[i].isEnabled() for i in range(11, 15))
    assert "HARDWARE OUTPUT DISABLED" in window.banner.text()
    assert window.springvr_table.rowCount() == 48
    assert window.springvr_table.columnCount() == 8
    assert [
        window.springvr_table.horizontalHeaderItem(column).text()
        for column in range(window.springvr_table.columnCount())
    ] == ["索引", "骨骼", "x", "y", "z", "w", "模长", "状态"]
    assert {
        group.title() for group in window.springvr_page.findChildren(QtWidgets.QGroupBox)
    } == {"连接与启动", "SDK 直映射", "原始姿态（高级）", "映射反馈", "完整性总览"}
    assert window.springvr_posture_group.isCheckable()
    assert not window.springvr_posture_group.isChecked()
    assert window.springvr_table.isHidden()
    window.close()
    application.processEvents()


def test_pico_tab_is_read_only_and_contains_only_pico_feedback() -> None:
    application = app()
    window = ControlStationWindow(
        queues(), DashboardState.initial("right", input_mode="pico")
    )

    assert {
        group.title() for group in window.pico_page.findChildren(QtWidgets.QGroupBox)
    } == {"连接与数据流", "五指摘要", "q16 映射", "安全与完整性"}
    assert set(window.pico_finger_status) == {
        "thumb", "index", "middle", "ring", "little"
    }
    assert all(
        isinstance(label, QtWidgets.QLabel)
        for label in (
            window.pico_endpoint_status,
            window.pico_stream_status,
            window.pico_counter_status,
            window.pico_target_q16_status,
            window.pico_actual_q16_status,
            window.pico_tracking_error_status,
            window.pico_control_status,
            window.pico_integrity_status,
            window.pico_next_step,
            *window.pico_finger_status.values(),
        )
    )
    assert window.pico_page.findChildren(QtWidgets.QPushButton) == []
    page_text = "\n".join(
        label.text() for label in window.pico_page.findChildren(QtWidgets.QLabel)
    )
    assert "Miiglove" not in page_text
    assert "摄像头" not in page_text

    window.close()
    application.processEvents()


def test_pico_mode_starts_with_every_arm_button_disabled_until_feedback() -> None:
    application = app()
    window = ControlStationWindow(
        queues(), DashboardState.initial("right", input_mode="pico")
    )

    assert not window.arm_button.isEnabled()
    assert not window.camera_arm_button.isEnabled()
    assert not window.safety_window.arm_button.isEnabled()

    window.close()
    application.processEvents()


def test_pico_feedback_updates_stream_fingers_q16_and_integrity() -> None:
    application = app()
    window = ControlStationWindow(
        queues(), DashboardState.initial("right", input_mode="pico")
    )

    window.update_pico(pico_feedback())

    assert all(
        term in window.pico_endpoint_status.text()
        for term in ("0.0.0.0:15030", "10.0.0.8:53120")
    )
    assert all(
        term in window.pico_stream_status.text()
        for term in ("手=right", "60.0 FPS", "12.5 ms", "sequence=42", "26/26")
    )
    assert all(
        term in window.pico_counter_status.text()
        for term in ("总帧=125", "有效=120", "拒绝=5", "丢帧=3", "乱序=2")
    )
    assert "弯曲 10%" in window.pico_finger_status["thumb"].text()
    assert "侧摆/对掌 -50%" in window.pico_finger_status["thumb"].text()
    assert "弯曲 50%" in window.pico_finger_status["little"].text()
    assert "15.0000" in window.pico_target_q16_status.text()
    assert "15.2500" in window.pico_actual_q16_status.text()
    assert "0.2500" in window.pico_tracking_error_status.text()
    assert "thumb_joint0" in window.pico_mapping_status.text()
    assert "5/5" in window.pico_integrity_status.text()
    assert "可以 ARM" in window.pico_next_step.text()
    assert window.arm_button.isEnabled()
    assert window.camera_arm_button.isEnabled()
    assert window.safety_window.arm_button.isEnabled()

    window.close()
    application.processEvents()


def _pico_checks(failed: str | None = None) -> tuple[tuple[str, bool, str], ...]:
    return tuple(
        (name, name != failed, "failed" if name == failed else "")
        for name in ("udp", "source", "hand", "tracking", "mapping")
    )


@pytest.mark.parametrize(
    "feedback",
    (
        pico_feedback(checks=_pico_checks()[:-1]),
        pico_feedback(
            checks=_pico_checks()[:-1] + (("tracking", True, "duplicate"),)
        ),
        pico_feedback(checks=_pico_checks() + (("unexpected", True, ""),)),
        pico_feedback(stale=True, ready=True),
        pico_feedback(frame_hand=None, tracked=False, ready=True),
        pico_feedback(tracked=False, ready=True),
        pico_feedback(frame_hand="left", ready=True),
    ),
    ids=(
        "partial-integrity",
        "duplicate-integrity",
        "unexpected-integrity",
        "ready-but-stale",
        "ready-without-frame",
        "ready-with-untracked-frame",
        "ready-with-wrong-hand-frame",
    ),
)
def test_pico_arm_gate_is_fail_closed_for_contradictory_feedback(
    feedback: PicoFeedback,
) -> None:
    application = app()
    window = ControlStationWindow(
        queues(), DashboardState.initial("right", input_mode="pico")
    )

    window.update_pico(feedback)

    assert not window.arm_button.isEnabled()
    assert not window.camera_arm_button.isEnabled()
    assert not window.safety_window.arm_button.isEnabled()

    window.close()
    application.processEvents()


@pytest.mark.parametrize(
    ("feedback", "expected", "arm_enabled"),
    (
        (
            pico_feedback(
                frame_hand=None,
                tracked=False,
                stale=True,
                ready=False,
                source=None,
                checks=_pico_checks("source"),
            ),
            "同一局域网",
            False,
        ),
        (
            pico_feedback(
                tracked=False,
                ready=False,
                checks=_pico_checks("tracking"),
            ),
            "移回头显视野",
            False,
        ),
        (
            pico_feedback(
                stale=True,
                ready=False,
                checks=_pico_checks("tracking"),
            ),
            "数据已超时",
            False,
        ),
        (
            pico_feedback(saturated_joint="little_joint2"),
            "关节限位",
            True,
        ),
    ),
    ids=("searching", "tracking-lost", "stale", "saturated"),
)
def test_pico_feedback_gives_explicit_next_step_and_gates_arm(
    feedback: PicoFeedback, expected: str, arm_enabled: bool
) -> None:
    application = app()
    window = ControlStationWindow(
        queues(), DashboardState.initial("right", input_mode="pico")
    )

    window.update_pico(feedback)

    assert expected in window.pico_next_step.text()
    assert window.arm_button.isEnabled() is arm_enabled
    assert window.camera_arm_button.isEnabled() is arm_enabled
    assert window.safety_window.arm_button.isEnabled() is arm_enabled
    if expected == "关节限位":
        assert "little_joint2" in window.pico_mapping_status.text()

    window.close()
    application.processEvents()


def test_pico_runtime_wrong_hand_error_prioritizes_selected_hand_guidance() -> None:
    application = app()
    window = ControlStationWindow(
        queues(), DashboardState.initial("right", input_mode="pico")
    )
    error = "PICO frame hand 'left' does not match selected hand 'right'"
    feedback = pico_feedback(
        frame_hand=None,
        tracked=False,
        stale=True,
        ready=False,
        source=None,
        last_error=error,
        checks=(
            ("udp", True, "0.0.0.0:15030"),
            ("source", False, ""),
            ("hand", False, "right"),
            ("tracking", False, error),
            ("mapping", False, error),
        ),
    )

    window.update_pico(feedback)

    assert "--hand right" in window.pico_next_step.text()
    assert "追踪 right 手" in window.pico_next_step.text()
    assert "同一局域网" not in window.pico_next_step.text()

    window.close()
    application.processEvents()


def test_pico_estop_overrides_ready_feedback_for_every_arm_button() -> None:
    application = app()
    window = ControlStationWindow(
        queues(), DashboardState.initial("right", input_mode="pico")
    )
    feedback = pico_feedback()
    window.update_pico(feedback)

    window.update_control_state(
        RuntimeSnapshot(
            1.0,
            feedback.command,
            estopped=True,
            input_mode="pico",
        )
    )

    assert "急停=是" in window.pico_control_status.text()
    assert not window.arm_button.isEnabled()
    assert not window.camera_arm_button.isEnabled()
    assert not window.safety_window.arm_button.isEnabled()

    window.close()
    application.processEvents()


def test_runtime_snapshot_updates_pico_feedback_when_present() -> None:
    application = app()
    channel = queues()
    window = ControlStationWindow(
        channel, DashboardState.initial("right", input_mode="pico")
    )
    feedback = pico_feedback()
    channel.snapshots.put(
        RuntimeSnapshot(
            0.25,
            feedback.command,
            input_mode="pico",
            pico=feedback,
        )
    )

    window._consume_snapshots()

    assert "60.0 FPS" in window.pico_stream_status.text()
    assert "10.0.0.8:53120" in window.pico_endpoint_status.text()
    assert window.arm_button.isEnabled()

    window.close()
    application.processEvents()


def test_safety_window_publishes_all_events_and_is_topmost() -> None:
    application = app()
    channel = queues()
    panel = SafetyControlWindow(
        channel, DashboardState.initial("left", input_mode="manual")
    )
    expected = (
        (panel.arm_button, SafetyEvent.ARM),
        (panel.hold_button, SafetyEvent.HOLD),
        (panel.resume_button, SafetyEvent.RESUME),
        (panel.disarm_button, SafetyEvent.DISARM),
        (panel.estop_button, SafetyEvent.ESTOP),
        (panel.reset_estop_button, SafetyEvent.RESET_ESTOP),
    )

    for button, event in expected:
        button.click()
        assert channel.events.get_nowait() is event
    assert panel.windowFlags() & QtCore.Qt.WindowStaysOnTopHint

    panel.close()
    application.processEvents()
    assert panel.isHidden()
    panel.show()
    assert panel.isVisible()
    panel.force_close()
    application.processEvents()


def test_main_and_safety_window_share_arm_gate_and_feedback() -> None:
    application = app()
    window = ControlStationWindow(
        queues(), DashboardState.initial("right", input_mode="springvr")
    )
    failed_checks = (
        ("sdk", True, ""),
        ("usb", True, ""),
        ("miiglove", True, ""),
        ("udp", True, ""),
        ("protocol", False, "stale"),
        ("mapping", True, ""),
        ("joint_data", True, ""),
    )
    not_ready = replace(
        springvr_feedback(complete=False, stale=True, checks=failed_checks),
        mapping_mode="direct",
        mapping_ready=True,
    )
    ready_checks = tuple(
        (name, True, "")
        for name in ("sdk", "usb", "miiglove", "udp", "protocol", "mapping", "joint_data")
    )
    ready = replace(
        springvr_feedback(complete=False, checks=ready_checks),
        mapping_mode="direct",
        mapping_ready=True,
        zero_status="session_open_zero",
        thumb_alignment_status="session_thumb_opposition",
    )

    window.update_springvr(not_ready)
    assert not springvr_arm_ready("springvr", not_ready)
    assert not window.arm_button.isEnabled()
    assert not window.safety_window.arm_button.isEnabled()

    window.update_springvr(ready)
    assert springvr_arm_ready("springvr", ready)
    assert window.arm_button.isEnabled()
    assert window.safety_window.arm_button.isEnabled()
    assert "0.2500" in window.safety_window.tracking_error.text()
    assert "session_thumb_opposition" in window.safety_window.mapping_status.text()

    window.update_control_state(
        RuntimeSnapshot(
            1.0,
            OfficialCommand20.from_values([255] * 20),
            estopped=True,
            input_mode="springvr",
        )
    )
    assert not window.arm_button.isEnabled()
    assert not window.safety_window.arm_button.isEnabled()

    window.close()
    application.processEvents()
    assert window.safety_window.isHidden()


def test_springvr_table_uses_official_names_read_only_and_highlights_selected_hand() -> None:
    application = app()
    window = ControlStationWindow(
        queues(), DashboardState.initial("right", input_mode="springvr")
    )

    assert window.springvr_table.item(13, 1).text() == "right_hand"
    assert window.springvr_table.item(18, 1).text() == "right_thumb_proximal"
    assert not (
        window.springvr_table.item(13, 2).flags() & QtCore.Qt.ItemIsEditable
    )
    highlighted = {
        row
        for row in range(48)
        if window.springvr_table.item(row, 0).background().color().name() == "#fff3b0"
    }
    assert highlighted == set(hand_bone_indices("right"))
    window.close()
    application.processEvents()


def test_springvr_buttons_publish_exact_reliable_actions() -> None:
    application = app()
    channel = queues()
    window = ControlStationWindow(
        channel, DashboardState.initial("right", input_mode="springvr")
    )
    window.springvr_thumb_button.setEnabled(True)

    expected = (
        (window.springvr_launch_button, SpringVrAction.LAUNCH_CHECK),
        (window.springvr_udp_button, SpringVrAction.CHECK_UDP),
        (window.springvr_open_button, SpringVrAction.CAPTURE_OPEN),
        (window.springvr_fist_button, SpringVrAction.CAPTURE_FIST),
        (window.springvr_side_button, SpringVrAction.CAPTURE_SIDE),
        (window.springvr_open_zero_button, SpringVrAction.CAPTURE_OPEN_ZERO),
        (window.springvr_thumb_button, SpringVrAction.CAPTURE_THUMB_OPPOSITION),
        (window.springvr_reset_zero_button, SpringVrAction.RESET_DIRECT_ZERO),
    )
    for button, action in expected:
        button.click()
        assert channel.events.get_nowait() is action
    window.close()
    application.processEvents()


def test_direct_mapping_shows_five_finger_feedback_and_allows_fresh_complete_sdk_data() -> None:
    application = app()
    window = ControlStationWindow(
        queues(), DashboardState.initial("right", input_mode="springvr")
    )
    metrics = tuple(
        SpringVrJointMetric(name, (index + 1) / 16.0, index == 0, index == 15)
        for index, name in enumerate(SDK_URDF_JOINT_TO_SLOT)
    )
    direct_checks = tuple(
        (name, True, "")
        for name in (
            "sdk",
            "usb",
            "miiglove",
            "udp",
            "protocol",
            "mapping",
            "joint_data",
        )
    )
    feedback = replace(
        springvr_feedback(complete=False, checks=direct_checks),
        mapping_mode="direct",
        mapping_ready=True,
        mapping_message="direct SDK mapping ready",
        zero_status="session_open_zero",
        zero_message="open zero applied for this session",
        joint_metrics=metrics,
        finger_flexion=(0.1, 0.2, 0.3, 0.4, 0.5),
        lateral=(-0.5, -0.25, 0.0, 0.25, 0.5),
    )

    window.update_springvr(feedback)

    assert not window.springvr_direct_group.isHidden()
    assert window.springvr_mapping_group.isHidden()
    assert "SDK 直映射" in window.springvr_direct_status.text()
    assert "会话张开零位" in window.springvr_zero_status.text()
    assert "10%" in window.springvr_finger_status["thumb"].text()
    assert "侧摆 -50%" in window.springvr_finger_status["thumb"].text()
    assert set(window.springvr_joint_bars) == set(SDK_URDF_JOINT_TO_SLOT)
    assert window.springvr_joint_bars["thumb_joint0"].value() == 6
    assert "死区" in window.springvr_joint_flags["thumb_joint0"].text()
    assert "限位" in window.springvr_joint_flags["little_joint2"].text()
    assert window.arm_button.isEnabled()
    assert window.camera_arm_button.isEnabled()
    window.close()
    application.processEvents()


def test_springvr_feedback_updates_all_metrics_quaternions_and_integrity() -> None:
    application = app()
    window = ControlStationWindow(
        queues(), DashboardState.initial("right", input_mode="springvr")
    )

    feedback = springvr_feedback()
    assert feedback.frame is not None
    feedback = replace(
        feedback,
        frame=replace(feedback.frame, raw_rotation_norms=(1.2,) * 48),
    )
    window.update_springvr(feedback)

    assert all(
        term in window.springvr_connection_status.text()
        for term in (
            "SDK: 通过",
            "USB: 通过",
            "Miiglove: 通过",
            "本地监听: 已绑定",
        )
    )
    assert "abc123" in window.springvr_sdk_status.text()
    assert all(
        term in window.springvr_stream_status.text()
        for term in (
            "30.0 FPS", "10.0 ms", "总帧=120", "有效=118", "拒绝=2",
            "丢帧=3", "乱序=1",
        )
    )
    assert all(
        term in window.springvr_protocol_status.text()
        for term in (
            "device=2", "hand=right", "command=0", "coordinate=local", "counter=42"
        )
    )
    assert "side" in window.springvr_calibration_status.text()
    assert "就绪" in window.springvr_calibration_status.text()
    assert "0.0" in window.springvr_raw20_status.text()
    assert "19.0" in window.springvr_raw20_status.text()
    assert "15.0000" in window.springvr_target_q16_status.text()
    assert "15.2500" in window.springvr_actual_q16_status.text()
    assert window.springvr_table.item(13, 6).text() == "1.2000"
    assert "正常" in window.springvr_table.item(13, 7).text()
    assert "7/7" in window.springvr_integrity_status.text()
    assert "SDK 文件" in window.springvr_integrity_details.text()
    assert "骨节活动" in window.springvr_integrity_details.text()
    assert window.arm_button.isEnabled()
    window.close()
    application.processEvents()


def test_springvr_table_uses_per_bone_motion_confirmation_and_shows_quaternion_errors() -> None:
    application = app()
    window = ControlStationWindow(
        queues(), DashboardState.initial("right", input_mode="springvr")
    )
    feedback = springvr_feedback(complete=False)
    confirmed = [False] * 48
    confirmed[13] = True
    feedback = replace(
        feedback,
        health=replace(
            feedback.health,
            quaternion_errors=3,
            motion_confirmed=tuple(confirmed),
        ),
    )
    window.update_springvr(feedback)
    assert "四元数错误=3" in window.springvr_stream_status.text()
    assert "活动已验证" in window.springvr_table.item(13, 7).text()
    assert "活动待验证" in window.springvr_table.item(18, 7).text()
    window.close()
    application.processEvents()


def test_springvr_mapping_feedback_shows_control_and_watchdog_state() -> None:
    application = app()
    window = ControlStationWindow(
        queues(), DashboardState.initial("right", input_mode="springvr")
    )

    window.update_springvr(springvr_feedback(stale=False))
    window.update_control_state(
        RuntimeSnapshot(
            0.25,
            OfficialCommand20.from_values([20] * 20),
            armed=True,
            hold=False,
            estopped=False,
            input_mode="springvr",
        )
    )

    assert all(
        term in window.springvr_control_status.text()
        for term in ("武装=是", "保持=否", "急停=否", "看门狗=正常")
    )
    window.close()
    application.processEvents()


def test_springvr_feedback_handles_no_frame_unknown_age_and_empty_q16() -> None:
    application = app()
    window = ControlStationWindow(
        queues(), DashboardState.initial("right", input_mode="springvr")
    )
    feedback = springvr_feedback(
        frame=None,
        age_ms=None,
        complete=False,
        stale=True,
        calibration_ready=False,
        checks=(("sdk", False, "missing"),),
        target_q16=(),
        actual_q16=(),
    )

    window.update_springvr(feedback)

    assert "-- ms" in window.springvr_stream_status.text()
    assert "等待有效帧" in window.springvr_protocol_status.text()
    assert "设置 → UDP" in window.springvr_protocol_status.text()
    assert "SDK=7652" in window.springvr_protocol_status.text()
    assert "CUSTOM=7654" in window.springvr_protocol_status.text()
    assert "广播=7655" in window.springvr_protocol_status.text()
    assert window.springvr_table.item(0, 2).text() == "--"
    assert "--" in window.springvr_target_q16_status.text()
    assert "0/1" in window.springvr_integrity_status.text()
    assert not window.arm_button.isEnabled()
    window.close()
    application.processEvents()


def test_springvr_arm_requires_all_integrity_checks_and_other_modes_do_not_regress() -> None:
    application = app()
    springvr_window = ControlStationWindow(
        queues(), DashboardState.initial("right", input_mode="springvr")
    )
    failed_checks = list(springvr_feedback().integrity_checks)
    failed_checks[3] = ("udp", False, "not bound")
    springvr_window.update_springvr(
        springvr_feedback(checks=tuple(failed_checks))
    )
    assert not springvr_window.arm_button.isEnabled()
    assert not springvr_window.camera_arm_button.isEnabled()

    manual_window = ControlStationWindow(queues(), DashboardState.initial("right"))
    assert manual_window.arm_button.isEnabled()
    assert manual_window.camera_arm_button.isEnabled()
    springvr_window.close()
    manual_window.close()
    application.processEvents()


def test_springvr_arm_requires_calibration_complete_motion_and_fresh_data() -> None:
    application = app()
    window = ControlStationWindow(
        queues(), DashboardState.initial("right", input_mode="springvr")
    )

    for feedback in (
        springvr_feedback(calibration_ready=False),
        springvr_feedback(complete=False),
        springvr_feedback(stale=True),
    ):
        window.update_springvr(feedback)
        assert not window.arm_button.isEnabled()

    window.update_springvr(springvr_feedback())
    assert window.arm_button.isEnabled()
    assert window.camera_arm_button.isEnabled()
    window.close()
    application.processEvents()


def test_runtime_snapshot_updates_springvr_feedback_when_present() -> None:
    application = app()
    channel = queues()
    window = ControlStationWindow(
        channel, DashboardState.initial("right", input_mode="springvr")
    )
    feedback = springvr_feedback()
    channel.snapshots.put(
        RuntimeSnapshot(
            0.25,
            OfficialCommand20.from_values([20] * 20),
            input_mode="springvr",
            springvr=feedback,
        )
    )

    window._consume_snapshots()

    assert "30.0 FPS" in window.springvr_stream_status.text()
    assert window.springvr_table.item(13, 1).text() == "right_hand"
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
