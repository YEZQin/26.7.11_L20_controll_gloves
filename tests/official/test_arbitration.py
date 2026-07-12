from __future__ import annotations

from l20_official.arbitration import ControlArbiter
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
