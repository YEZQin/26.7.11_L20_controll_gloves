from __future__ import annotations

import math
from pathlib import Path
from queue import Queue

import pytest

import l20_official.runtime as runtime_module
from l20_official.frames import ControlMode, RuntimeSnapshot, SafetyEvent
from l20_official.protocol import OfficialCommand20
from l20_official.runtime import OfficialRuntime, RuntimeConfig, RuntimeQueues
from l20_official.springvr_calibration import (
    CalibrationChannel,
    CalibrationStage,
    ProjectionTerm,
    SpringVrCalibration,
)
from l20_official.springvr_frames import SpringVrAction, SpringVrPreflight
from l20_official.springvr_protocol import SpringVrFrame


IDENTITY = (0.0, 0.0, 0.0, 1.0)


def _frame(
    *,
    counter: int = 1,
    received_at: float = 1.0,
    device_id: int = 2,
    command: int = 0,
    rotations: tuple[tuple[float, float, float, float], ...] | None = None,
) -> SpringVrFrame:
    return SpringVrFrame(
        received_at=received_at,
        device_id=device_id,
        id_quantity=1,
        command=command,
        coordinate_space="local",
        positions=((0.0, 0.0, 0.0),) * 8,
        blendshapes=(0.0,) * 53,
        rotations=rotations or (IDENTITY,) * 48,
        counter=counter,
    )


class FakeReceiver:
    def __init__(self, frames: list[SpringVrFrame] | None = None) -> None:
        self.frames = list(frames or [])
        self.closed = False
        self.address = ("0.0.0.0", 7655)

    def receive_once(self, *, timeout: float | None = None) -> SpringVrFrame:
        assert timeout == 0.0
        if not self.frames:
            raise BlockingIOError
        return self.frames.pop(0)

    def close(self) -> None:
        self.closed = True


class FakeLauncher:
    def __init__(self, result: SpringVrPreflight) -> None:
        self.result = result
        self.calls = 0

    def check_and_launch(self) -> SpringVrPreflight:
        self.calls += 1
        return self.result


def _queues() -> RuntimeQueues:
    return RuntimeQueues(Queue(maxsize=1), Queue(), Queue(maxsize=1), Queue(maxsize=1))


def _calibration(*, fingerprint: str = "abc") -> SpringVrCalibration:
    channels = []
    for slot in (0, 1, 2, 3, 4, 15, 16, 17, 18, 19):
        channels.append(
            CalibrationChannel(
                slot,
                (ProjectionTerm(18, (1.0, 0.0, 0.0), 1.0),),
                0.0,
                0.0,
                1.0,
                255.0,
                255.0,
                0.0,
            )
        )
    for slot in (5, 6, 7, 8, 9, 10):
        channels.append(
            CalibrationChannel(
                slot,
                (ProjectionTerm(18, (0.0, 1.0, 0.0), 1.0),),
                -1.0,
                0.0,
                1.0,
                0.0,
                127.0,
                255.0,
            )
        )
    return SpringVrCalibration(
        1,
        2,
        "right",
        "local",
        fingerprint,
        (IDENTITY,) * 48,
        tuple(sorted(channels, key=lambda channel: channel.slot)),
        (1.0,) * 16,
    )


def _axis_angle_x(angle: float) -> tuple[float, float, float, float]:
    return (math.sin(angle / 2.0), 0.0, 0.0, math.cos(angle / 2.0))


def test_springvr_config_defaults_are_official_udp_defaults() -> None:
    config = RuntimeConfig(hand="right", input="springvr")

    assert (config.springvr_host, config.springvr_port) == ("0.0.0.0", 7655)
    assert config.springvr_launch
    assert config.springvr_device_id is None
    assert config.springvr_sdk_root is None
    assert config.springvr_calibration_path is None


@pytest.mark.parametrize("port", [-1, 65536])
def test_springvr_config_rejects_invalid_udp_port(port: int) -> None:
    with pytest.raises(ValueError, match="springvr_port"):
        RuntimeConfig(input="springvr", springvr_port=port)


@pytest.mark.parametrize("device_id", [0, 13, True])
def test_springvr_config_rejects_invalid_device_id(device_id: object) -> None:
    with pytest.raises(ValueError, match="springvr_device_id"):
        RuntimeConfig(input="springvr", springvr_device_id=device_id)  # type: ignore[arg-type]


def test_springvr_mode_is_distinct_and_never_auto_arms() -> None:
    runtime = OfficialRuntime(
        RuntimeConfig(hand="right", input="springvr", springvr_launch=False),
        springvr_receiver=FakeReceiver(),
    )

    assert runtime.arbiter.mode is ControlMode.SPRINGVR
    assert not runtime.arbiter.armed


def test_springvr_stale_transition_disarms_exactly_once() -> None:
    receiver = FakeReceiver([_frame(received_at=1.0)])
    runtime = OfficialRuntime(
        RuntimeConfig(hand="right", input="springvr", springvr_launch=False),
        springvr_receiver=receiver,
    )
    events: list[SafetyEvent] = []
    original = runtime._handle_safety_event

    def record(event: SafetyEvent, *, now: float) -> None:
        events.append(SafetyEvent(event))
        original(event, now=now)

    runtime._handle_safety_event = record  # type: ignore[method-assign]
    runtime.arbiter.arm(now=0.0)
    runtime._poll_springvr(now=0.0, wall_now=1.0)
    runtime._poll_springvr(now=0.2, wall_now=1.151)
    runtime._poll_springvr(now=0.3, wall_now=1.3)

    decision = runtime.arbiter.tick(0.3)
    assert events.count(SafetyEvent.DISARM) == 1
    assert decision.hold and not decision.armed


def test_springvr_recovery_does_not_auto_arm() -> None:
    receiver = FakeReceiver([_frame(counter=1, received_at=1.0)])
    runtime = OfficialRuntime(
        RuntimeConfig(hand="right", input="springvr", springvr_launch=False),
        springvr_receiver=receiver,
    )
    runtime.arbiter.arm(now=0.0)
    runtime._poll_springvr(now=0.0, wall_now=1.0)
    runtime._poll_springvr(now=0.2, wall_now=1.151)
    receiver.frames.append(_frame(counter=2, received_at=1.2))

    runtime._poll_springvr(now=0.25, wall_now=1.2)

    assert not runtime.arbiter.armed
    assert runtime.arbiter.hold


def test_poll_filters_non_pose_and_wrong_device_then_uses_latest_valid_frame() -> None:
    receiver = FakeReceiver(
        [
            _frame(counter=1, device_id=2, command=4),
            _frame(counter=2, device_id=3),
            _frame(counter=3, device_id=2),
        ]
    )
    runtime = OfficialRuntime(
        RuntimeConfig(
            hand="right", input="springvr", springvr_launch=False, springvr_device_id=2
        ),
        springvr_receiver=receiver,
    )

    runtime._poll_springvr(now=0.0, wall_now=1.0)
    feedback = runtime._springvr_feedback(wall_now=1.0)

    assert feedback.frame is not None and feedback.frame.counter == 3
    assert feedback.health.total == 3
    assert feedback.health.valid == 1
    assert feedback.health.rejected == 2
    assert len(feedback.frame.rotations) == 48
    assert len(feedback.command.values) == 20


def test_receiver_decode_errors_are_counted_without_stopping_runtime() -> None:
    class InvalidThenEmpty(FakeReceiver):
        def __init__(self) -> None:
            super().__init__()
            self.once = True

        def receive_once(self, *, timeout: float | None = None) -> SpringVrFrame:
            if self.once:
                self.once = False
                raise ValueError("bad SpringVR datagram")
            raise BlockingIOError

    runtime = OfficialRuntime(
        RuntimeConfig(input="springvr", springvr_launch=False),
        springvr_receiver=InvalidThenEmpty(),
    )

    runtime._poll_springvr(now=0.0, wall_now=1.0)

    health = runtime._springvr_feedback(wall_now=1.0).health
    assert health.rejected == 1
    assert health.last_error == "bad SpringVR datagram"


def test_springvr_actions_are_drained_before_safety_conversion() -> None:
    preflight = SpringVrPreflight(True, True, "driver=1", True, False, False, "ok", "abc")
    launcher = FakeLauncher(preflight)
    runtime = OfficialRuntime(
        RuntimeConfig(input="springvr", springvr_launch=False),
        springvr_receiver=FakeReceiver(),
        springvr_launcher=launcher,
    )
    runtime.queues = _queues()
    runtime.queues.events.put(SpringVrAction.LAUNCH_CHECK)
    runtime.queues.events.put(SpringVrAction.CHECK_UDP)

    runtime._drain_events(now=0.0)

    assert launcher.calls == 1
    assert runtime.springvr_preflight.sdk_ok
    assert runtime.springvr_preflight.udp_bound


def test_snapshot_accepts_immutable_springvr_feedback_as_final_field() -> None:
    runtime = OfficialRuntime(
        RuntimeConfig(input="springvr", springvr_launch=False),
        springvr_receiver=FakeReceiver([_frame()]),
    )
    runtime._poll_springvr(now=0.0, wall_now=1.0)
    feedback = runtime._springvr_feedback(wall_now=1.0)

    snapshot = RuntimeSnapshot(
        0.0,
        OfficialCommand20.from_values([255] * 20),
        input_mode="springvr",
        springvr=feedback,
    )

    assert snapshot.springvr is feedback
    assert tuple(name for name, _ok, _detail in feedback.integrity_checks) == (
        "sdk",
        "usb",
        "miiglove",
        "udp",
        "protocol",
        "calibration",
        "motion",
    )


def test_startup_uses_injected_launcher_and_receiver_without_hardware_calls() -> None:
    preflight = SpringVrPreflight(True, True, "driver=1", True, False, False, "ok", "abc")
    launcher = FakeLauncher(preflight)
    receiver = FakeReceiver()
    runtime = OfficialRuntime(
        RuntimeConfig(input="springvr", springvr_launch=True),
        springvr_receiver=receiver,
        springvr_launcher=launcher,
    )

    runtime._start_springvr()

    assert launcher.calls == 1
    assert runtime.springvr_receiver is receiver
    assert runtime.springvr_preflight.udp_bound


def test_one_click_launch_check_retries_udp_binding_with_injected_factory() -> None:
    preflight = SpringVrPreflight(True, True, "driver=1", True, False, False, "ok", "abc")
    launcher = FakeLauncher(preflight)
    receiver = FakeReceiver()
    factory_calls: list[tuple[str, int]] = []

    def factory(host: str, port: int) -> FakeReceiver:
        factory_calls.append((host, port))
        return receiver

    runtime = OfficialRuntime(
        RuntimeConfig(input="springvr", springvr_launch=False),
        springvr_launcher=launcher,
        springvr_receiver_factory=factory,  # type: ignore[arg-type]
    )

    runtime._handle_springvr_action(SpringVrAction.LAUNCH_CHECK)

    assert launcher.calls == 1
    assert factory_calls == [("0.0.0.0", 7655)]
    assert runtime.springvr_receiver is receiver
    assert runtime.springvr_preflight.udp_bound


def test_startup_loads_matching_calibration_and_maps_only_then(tmp_path: Path) -> None:
    calibration_path = tmp_path / "device-2-right.json"
    _calibration().save(calibration_path)
    launcher = FakeLauncher(
        SpringVrPreflight(True, True, "driver=1", True, False, False, "ok", "abc")
    )
    rotations = list((IDENTITY,) * 48)
    rotations[18] = _axis_angle_x(0.5)
    receiver = FakeReceiver([_frame(counter=1, rotations=tuple(rotations))])
    runtime = OfficialRuntime(
        RuntimeConfig(
            hand="right",
            input="springvr",
            springvr_device_id=2,
            springvr_calibration_path=calibration_path,
        ),
        springvr_receiver=receiver,
        springvr_launcher=launcher,
    )

    runtime._start_springvr()
    runtime.arbiter.arm(now=0.0)
    runtime._poll_springvr(now=0.01, wall_now=1.0)
    feedback = runtime._springvr_feedback(wall_now=1.0)

    assert feedback.calibration_ready
    assert feedback.command.values[0] == pytest.approx(127.5)
    assert runtime.arbiter.tick(0.01).command == feedback.command


def test_first_device_frame_loads_default_device_hand_calibration(
    monkeypatch, tmp_path: Path
) -> None:
    monkeypatch.setenv("LOCALAPPDATA", str(tmp_path))
    calibration_path = (
        tmp_path
        / "L20Control"
        / "springvr_calibration"
        / "device-2-right.json"
    )
    _calibration().save(calibration_path)
    launcher = FakeLauncher(
        SpringVrPreflight(True, True, "driver=1", True, False, False, "ok", "abc")
    )
    rotations = list((IDENTITY,) * 48)
    rotations[18] = _axis_angle_x(0.5)
    runtime = OfficialRuntime(
        RuntimeConfig(hand="right", input="springvr"),
        springvr_receiver=FakeReceiver([_frame(rotations=tuple(rotations))]),
        springvr_launcher=launcher,
    )
    runtime._start_springvr()
    runtime.arbiter.arm(now=0.0)

    runtime._poll_springvr(now=0.01, wall_now=1.0)

    feedback = runtime._springvr_feedback(wall_now=1.0)
    assert feedback.calibration_ready
    assert feedback.command.values[0] == pytest.approx(127.5)


def test_mismatched_calibration_identity_fails_closed(tmp_path: Path) -> None:
    calibration_path = tmp_path / "device-2-right.json"
    _calibration(fingerprint="old-sdk").save(calibration_path)
    launcher = FakeLauncher(
        SpringVrPreflight(True, True, "driver=1", True, False, False, "ok", "new-sdk")
    )
    runtime = OfficialRuntime(
        RuntimeConfig(
            hand="right",
            input="springvr",
            springvr_device_id=2,
            springvr_calibration_path=calibration_path,
        ),
        springvr_receiver=FakeReceiver(),
        springvr_launcher=launcher,
    )

    runtime._start_springvr()

    assert runtime.springvr_calibration is None
    assert "fingerprint" in runtime.springvr_preflight.message.lower()


def test_guided_actions_capture_open_fist_side_and_persist_calibration(
    monkeypatch, tmp_path: Path
) -> None:
    captures: list[tuple[CalibrationStage, int]] = []
    finished: list[tuple[int, str, str]] = []

    class Session:
        def __init__(self, hand, presets):
            assert hand == "right"
            assert len(presets["张开"]) == len(presets["握拳"]) == 20

        def capture(self, stage, frames):
            captures.append((stage, len(frames)))

        def finish(self, *, device_id, coordinate_space, sdk_fingerprint):
            finished.append((device_id, coordinate_space, sdk_fingerprint))
            return _calibration(fingerprint=sdk_fingerprint)

    monkeypatch.setattr(runtime_module, "SpringVrCalibrationSession", Session)
    target = tmp_path / "saved.json"
    launcher = FakeLauncher(
        SpringVrPreflight(True, True, "driver=1", True, False, False, "ok", "abc")
    )
    receiver = FakeReceiver()
    runtime = OfficialRuntime(
        RuntimeConfig(
            hand="right",
            input="springvr",
            springvr_device_id=2,
            springvr_calibration_path=target,
        ),
        springvr_receiver=receiver,
        springvr_launcher=launcher,
    )
    runtime._start_springvr()

    counter = 1
    for action, count in (
        (SpringVrAction.CAPTURE_OPEN, 30),
        (SpringVrAction.CAPTURE_FIST, 30),
        (SpringVrAction.CAPTURE_SIDE, 60),
    ):
        runtime._handle_springvr_action(action)
        receiver.frames.extend(
            _frame(counter=value, received_at=1.0 + value / 1000.0)
            for value in range(counter, counter + count)
        )
        counter += count
        runtime._poll_springvr(now=counter / 1000.0, wall_now=1.0 + counter / 1000.0)

    assert captures == [
        (CalibrationStage.OPEN, 30),
        (CalibrationStage.FIST, 30),
        (CalibrationStage.SIDE, 60),
    ]
    assert finished == [(2, "local", "abc")]
    assert runtime.springvr_calibration is not None
    assert target.is_file()


def test_guided_calibration_rejects_out_of_order_stage() -> None:
    runtime = OfficialRuntime(
        RuntimeConfig(input="springvr", springvr_launch=False),
        springvr_receiver=FakeReceiver(),
    )

    runtime._handle_springvr_action(SpringVrAction.CAPTURE_FIST)

    assert runtime.springvr_calibration_stage is None
    assert "open" in runtime.springvr_preflight.message.lower()


def test_arm_is_rejected_until_springvr_integrity_is_ready(tmp_path: Path) -> None:
    calibration_path = tmp_path / "device-2-right.json"
    _calibration().save(calibration_path)
    launcher = FakeLauncher(
        SpringVrPreflight(True, True, "driver=1", True, False, False, "ok", "abc")
    )
    runtime = OfficialRuntime(
        RuntimeConfig(
            hand="right",
            input="springvr",
            springvr_device_id=2,
            springvr_calibration_path=calibration_path,
        ),
        springvr_receiver=FakeReceiver(),
        springvr_launcher=launcher,
    )
    runtime._start_springvr()

    runtime._handle_safety_event(SafetyEvent.ARM, now=0.0)

    assert not runtime.arbiter.armed
    assert runtime.arbiter.hold
