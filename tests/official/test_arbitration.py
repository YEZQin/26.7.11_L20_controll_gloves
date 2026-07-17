from __future__ import annotations

import pytest

from l20_official.arbitration import WATCHDOG_MODES, CommandSmoother, ControlArbiter
from l20_official.frames import ControlMode, SafetyEvent, SourceFrame
from l20_official.protocol import OfficialCommand20


def command(value: float) -> OfficialCommand20:
    return OfficialCommand20.from_values([value] * 20)


def frame(source: str, timestamp: float, sequence: int, value: float = 0) -> SourceFrame:
    return SourceFrame(timestamp, sequence, source, "right", command(value))


def test_only_selected_source_can_drive() -> None:
    arbiter = ControlArbiter(command(255), watchdog_seconds=0.150)
    arbiter.select_mode(ControlMode.GLOVE, now=1.0)
    arbiter.arm(now=1.0)
    assert not arbiter.ingest(frame("manual", 1.01, 1, 10))
    assert arbiter.ingest(frame("glove", 1.02, 1, 20))
    decision = arbiter.tick(1.03)
    assert decision.command == command(20)
    assert decision.emit


def test_glove_watchdog_holds_and_disarms() -> None:
    arbiter = ControlArbiter(command(255), watchdog_seconds=0.150)
    arbiter.select_mode(ControlMode.GLOVE, now=1.0)
    arbiter.arm(now=1.0)
    assert arbiter.ingest(frame("glove", 1.0, 1, 20))
    result = arbiter.tick(1.151)
    assert result.hold
    assert not result.armed


def test_camera_requires_arm_and_disarms_after_150ms() -> None:
    arbiter = ControlArbiter(command(255), watchdog_seconds=0.150)
    arbiter.select_mode(ControlMode.CAMERA, now=0.0)
    assert not arbiter.ingest(frame("camera", 0.01, 1, 20))
    arbiter.arm(now=0.01)
    assert arbiter.ingest(frame("camera", 0.02, 2, 20))
    result = arbiter.tick(0.171)
    assert result.hold
    assert not result.armed


def test_springvr_requires_explicit_arm_and_starts_in_hold() -> None:
    arbiter = ControlArbiter(command(255), watchdog_seconds=0.150)
    arbiter.select_mode(ControlMode.SPRINGVR, now=0.0)

    initial = arbiter.tick(0.0)
    assert initial.hold and not initial.armed
    assert not arbiter.ingest(frame("springvr", 0.01, 1, 20))
    assert arbiter.last_command == command(255)

    arbiter.handle(SafetyEvent.ARM, now=0.02)
    assert arbiter.ingest(frame("springvr", 0.03, 2, 20))
    assert arbiter.tick(0.03).command == command(20)


def test_pico_is_a_watched_mode_that_requires_arm() -> None:
    assert ControlMode.PICO in WATCHDOG_MODES
    arbiter = ControlArbiter(command(255), watchdog_seconds=0.150)
    arbiter.select_mode(ControlMode.PICO, now=0.0)

    assert not arbiter.ingest(frame("pico", 0.01, 1, 20))
    arbiter.arm(now=0.01)
    assert arbiter.ingest(frame("pico", 0.02, 2, 20))

    decision = arbiter.tick(0.171)
    assert decision.hold
    assert not decision.armed


@pytest.mark.parametrize(
    "mode",
    [
        ControlMode.GLOVE,
        ControlMode.CAMERA,
        ControlMode.ROS2,
        ControlMode.SPRINGVR,
        ControlMode.PICO,
    ],
)
def test_resume_cannot_clear_hold_for_an_unarmed_watchdog_mode(mode: ControlMode) -> None:
    arbiter = ControlArbiter(command(255))
    arbiter.select_mode(mode, now=0.0)
    arbiter.handle(SafetyEvent.DISARM, now=0.01)
    arbiter.handle(SafetyEvent.RESUME, now=0.02)
    decision = arbiter.tick(0.02)
    assert decision.hold and not decision.armed


def test_resume_still_clears_hold_after_watchdog_mode_is_armed() -> None:
    arbiter = ControlArbiter(command(255))
    arbiter.select_mode(ControlMode.SPRINGVR, now=0.0)
    arbiter.arm(now=0.01)
    arbiter.handle(SafetyEvent.HOLD, now=0.02)
    arbiter.handle(SafetyEvent.RESUME, now=0.03)
    assert not arbiter.tick(0.03).hold


def test_pico_hold_stays_latched_until_explicit_resume() -> None:
    arbiter = ControlArbiter(command(255))
    arbiter.select_mode(ControlMode.PICO, now=0.0)
    arbiter.arm(now=0.0)
    assert arbiter.ingest(frame("pico", 0.01, 1, 20))
    arbiter.handle(SafetyEvent.HOLD, now=0.02)
    arbiter.handle(SafetyEvent.ARM, now=0.025)

    assert not arbiter.ingest(frame("pico", 0.03, 2, 30))
    held = arbiter.tick(0.03)
    assert held.armed and held.hold and held.command == command(20)

    arbiter.handle(SafetyEvent.RESUME, now=0.04)
    assert arbiter.ingest(frame("pico", 0.05, 3, 30))
    assert not arbiter.tick(0.05).hold


def test_estop_has_priority_and_requires_explicit_reset() -> None:
    arbiter = ControlArbiter(command(255))
    arbiter.select_mode(ControlMode.GLOVE, now=1.0)
    arbiter.arm(now=1.0)
    arbiter.handle(SafetyEvent.ESTOP, now=1.01)
    assert not arbiter.ingest(frame("glove", 1.02, 1, 20))
    assert arbiter.tick(1.03).estopped
    arbiter.handle(SafetyEvent.RESET_ESTOP, now=1.04)
    assert not arbiter.tick(1.05).estopped
    assert not arbiter.tick(1.05).armed


def test_rejects_reordered_frames_and_caps_output_at_30_hz() -> None:
    arbiter = ControlArbiter(command(255), rate_hz=30)
    arbiter.select_mode(ControlMode.MANUAL, now=0.0)
    assert arbiter.ingest(frame("manual", 0.0, 2, 10))
    assert arbiter.tick(0.0).emit
    assert not arbiter.ingest(frame("manual", 0.01, 2, 20))
    assert arbiter.ingest(frame("manual", 0.02, 3, 30))
    assert not arbiter.tick(0.02).emit
    assert arbiter.tick(1 / 30).emit


def test_arm_event_reenables_glove_after_watchdog() -> None:
    arbiter = ControlArbiter(command(255), watchdog_seconds=0.150)
    arbiter.select_mode(ControlMode.GLOVE, now=0.0)
    arbiter.handle(SafetyEvent.ARM, now=0.0)
    assert arbiter.ingest(frame("glove", 0.01, 1, 20))
    assert not arbiter.tick(0.2).armed
    arbiter.handle(SafetyEvent.ARM, now=0.21)
    assert arbiter.ingest(frame("glove", 0.22, 2, 30))


def test_command_smoother_limits_each_simulation_step() -> None:
    smoother = CommandSmoother(command(255), max_delta_per_second=600)
    first = smoother.apply(command(0), dt=0.002)
    second = smoother.apply(command(0), dt=0.002)
    assert first.values[0] == pytest.approx(253.8)
    assert second.values[0] == pytest.approx(252.6)
