from __future__ import annotations

from dataclasses import replace
import math
from pathlib import Path
from queue import Queue
from types import SimpleNamespace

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
    coordinate_space: str = "local",
    rotations: tuple[tuple[float, float, float, float], ...] | None = None,
) -> SpringVrFrame:
    return SpringVrFrame(
        received_at=received_at,
        device_id=device_id,
        id_quantity=1,
        command=command,
        coordinate_space=coordinate_space,
        positions=((0.0, 0.0, 0.0),) * 8,
        blendshapes=(0.0,) * 53,
        rotations=rotations or (IDENTITY,) * 48,
        counter=counter,
    )


class FakeReceiver:
    def __init__(self, frames: list[SpringVrFrame] | None = None) -> None:
        self.frames = list(frames or [])
        self.closed = False
        self.address = ("0.0.0.0", 7652)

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


class RecordingBackend:
    backend_name = "recording"
    time_step = 0.002
    model = None
    data = None

    def __init__(self) -> None:
        self.holds = 0
        self.commands: list[dict[str, float]] = []
        self.steps = 0

    def load(self) -> None:
        pass

    def poll_keys(self) -> set[str]:
        return set()

    def hold(self) -> None:
        self.holds += 1

    def command(self, command: dict[str, float]) -> None:
        self.commands.append(command)

    def step(self) -> None:
        self.steps += 1

    def get_state(self):
        return SimpleNamespace(positions={}, simulation_time=self.steps * self.time_step)

    def shutdown(self) -> None:
        pass


def _queues() -> RuntimeQueues:
    return RuntimeQueues(Queue(maxsize=1), Queue(), Queue(maxsize=1), Queue(maxsize=1))


def _calibration(
    *,
    fingerprint: str = "abc",
    device_id: int = 2,
    hand: str = "right",
    coordinate_space: str = "local",
) -> SpringVrCalibration:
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
        device_id,
        hand,
        coordinate_space,
        fingerprint,
        (IDENTITY,) * 48,
        tuple(sorted(channels, key=lambda channel: channel.slot)),
        (1.0,) * 16,
    )


def _axis_angle_x(angle: float) -> tuple[float, float, float, float]:
    return (math.sin(angle / 2.0), 0.0, 0.0, math.cos(angle / 2.0))


def _axis_angle_y(angle: float) -> tuple[float, float, float, float]:
    return (0.0, math.sin(angle / 2.0), 0.0, math.cos(angle / 2.0))


def _moving_selected_rotations(angle: float) -> tuple[tuple[float, float, float, float], ...]:
    rotations = list((IDENTITY,) * 48)
    rotation = _axis_angle_x(angle)
    for bone in (13,) + tuple(range(18, 33)):
        rotations[bone] = rotation
    return tuple(rotations)


def test_springvr_config_defaults_are_official_udp_defaults() -> None:
    config = RuntimeConfig(hand="right", input="springvr")

    assert (config.springvr_host, config.springvr_port) == ("0.0.0.0", 7652)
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
    assert runtime.arbiter.hold


def test_unarmed_springvr_mapping_cannot_change_arbiter_command_then_arm_allows_it(
    tmp_path: Path,
) -> None:
    path = tmp_path / "calibration.json"
    _calibration().save(path)
    receiver = FakeReceiver([
        _frame(counter=1, rotations=_moving_selected_rotations(0.5)),
    ])
    runtime = OfficialRuntime(
        RuntimeConfig(
            input="springvr", springvr_launch=False, springvr_device_id=2,
            springvr_retarget="calibrated",
            springvr_calibration_path=path,
        ),
        springvr_receiver=receiver,
    )
    runtime._load_springvr_calibration()

    runtime._poll_springvr(now=0.01, wall_now=1.0)
    assert runtime.arbiter.last_command == runtime.safe_command
    assert runtime.arbiter.tick(0.01).hold

    runtime.arbiter.arm(now=0.02)
    receiver.frames.append(
        _frame(counter=2, received_at=1.01, rotations=_moving_selected_rotations(0.5))
    )
    runtime._poll_springvr(now=0.03, wall_now=1.01)
    assert runtime.arbiter.last_command.values[0] == pytest.approx(127.5)


def test_full_runtime_holds_backend_and_never_commands_before_springvr_arm(
    tmp_path: Path,
) -> None:
    path = tmp_path / "calibration.json"
    _calibration().save(path)
    backend = RecordingBackend()
    runtime = OfficialRuntime(
        RuntimeConfig(
            input="springvr", springvr_launch=False, springvr_device_id=2,
            springvr_retarget="calibrated",
            springvr_calibration_path=path,
        ),
        backend=backend,  # type: ignore[arg-type]
        springvr_receiver=FakeReceiver([
            _frame(counter=1, rotations=_moving_selected_rotations(0.5))
        ]),
    )
    runtime.queues.events.put(SafetyEvent.RESUME)

    result = runtime.run(max_frames=1)

    assert result.hold and not result.armed
    assert backend.holds == 1
    assert backend.commands == []
    assert result.final_command == runtime.safe_command


def test_full_runtime_uses_same_high_resolution_clock_for_receive_age(
    monkeypatch,
) -> None:
    clock_values = iter((10.0, 10.001))
    snapshots: list[RuntimeSnapshot] = []
    monkeypatch.setattr(
        runtime_module,
        "_publish_latest",
        lambda _channel, value: snapshots.append(value),
    )
    runtime = OfficialRuntime(
        RuntimeConfig(
            input="springvr",
            springvr_launch=False,
            springvr_device_id=2,
        ),
        backend=RecordingBackend(),  # type: ignore[arg-type]
        springvr_receiver=FakeReceiver([_frame(received_at=10.0)]),
        springvr_clock=lambda: next(clock_values),
    )

    runtime.run(max_frames=1)
    snapshot = snapshots[-1]

    assert snapshot.springvr is not None
    assert snapshot.springvr.health.frame_age_ms == pytest.approx(1.0)


def test_runtime_rejects_single_frame_angular_spike_without_changing_target_and_recovers(
    tmp_path: Path,
) -> None:
    path = tmp_path / "calibration.json"
    _calibration().save(path)
    receiver = FakeReceiver([
        _frame(counter=1, received_at=1.0),
        _frame(counter=2, received_at=1.01, rotations=_moving_selected_rotations(0.1)),
        _frame(counter=3, received_at=1.02, rotations=_moving_selected_rotations(0.1)),
        _frame(counter=4, received_at=1.03, rotations=_moving_selected_rotations(0.1)),
    ])
    runtime = OfficialRuntime(
        RuntimeConfig(
            input="springvr", springvr_device_id=2,
            springvr_retarget="calibrated",
            springvr_calibration_path=path,
        ),
        springvr_receiver=receiver,
        springvr_launcher=FakeLauncher(
            SpringVrPreflight(True, True, "driver=1", True, False, False, "ok", "abc")
        ),
    )
    runtime._start_springvr()
    runtime._poll_springvr(now=0.0, wall_now=1.03)
    runtime._handle_safety_event(SafetyEvent.ARM, now=0.01)
    assert runtime.arbiter.armed

    receiver.frames.append(
        _frame(counter=5, received_at=1.05, rotations=_moving_selected_rotations(0.5))
    )
    runtime._poll_springvr(now=0.02, wall_now=1.05)
    accepted_command = runtime.arbiter.last_command
    accepted_health = runtime.springvr_health.snapshot(1.05)
    backend = RecordingBackend()
    backend.commands.append(runtime.mapper.to_q21(accepted_command))

    receiver.frames.append(
        _frame(counter=6, received_at=1.06, rotations=_moving_selected_rotations(3.0))
    )
    runtime._poll_springvr(now=0.03, wall_now=1.06)
    rejected = runtime.springvr_health.snapshot(1.06)
    backend.commands.append(runtime.mapper.to_q21(runtime.arbiter.last_command))
    assert rejected.rejected == accepted_health.rejected + 1
    assert rejected.valid == accepted_health.valid
    assert rejected.last_counter == 5
    assert runtime.arbiter.last_command == accepted_command
    assert backend.commands[-1] == backend.commands[-2]

    receiver.frames.append(
        _frame(counter=7, received_at=1.07, rotations=_moving_selected_rotations(0.6))
    )
    runtime._poll_springvr(now=0.04, wall_now=1.07)
    assert runtime.springvr_health.snapshot(1.07).last_counter == 7
    assert runtime.arbiter.last_command != accepted_command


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
        springvr_receiver_factory=lambda _host, _port: FakeReceiver(),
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
        RuntimeConfig(
            input="springvr",
            springvr_launch=False,
            springvr_retarget="calibrated",
        ),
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


def test_direct_mode_maps_fixed_device_without_loading_calibration(tmp_path: Path) -> None:
    rotations = list((IDENTITY,) * 48)
    rotations[21] = _axis_angle_x(1.0)
    rotations[22] = _axis_angle_x(0.8)
    rotations[23] = _axis_angle_x(0.6)
    runtime = OfficialRuntime(
        RuntimeConfig(
            hand="right",
            input="springvr",
            springvr_launch=False,
            springvr_device_id=2,
            springvr_calibration_path=tmp_path / "must-not-be-loaded.json",
        ),
        springvr_receiver=FakeReceiver(
            [_frame(counter=1, rotations=tuple(rotations))]
        ),
    )
    runtime.springvr_preflight = SpringVrPreflight(
        True, True, "driver=1", True, False, True, "ok", "abc"
    )

    runtime._poll_springvr(now=0.01, wall_now=1.0)
    feedback = runtime._springvr_feedback(wall_now=1.0)

    assert runtime.springvr_calibration is None
    assert runtime.springvr_direct_retargeter is not None
    assert feedback.mapping_mode == "direct"
    assert feedback.mapping_ready
    assert feedback.command != runtime.safe_command
    assert len(feedback.joint_metrics) == 16
    assert tuple(name for name, _ok, _detail in feedback.integrity_checks) == (
        "sdk",
        "usb",
        "miiglove",
        "udp",
        "protocol",
        "mapping",
        "joint_data",
    )


def test_direct_mode_can_arm_with_valid_joint_data_without_motion_gesture() -> None:
    runtime = OfficialRuntime(
        RuntimeConfig(
            hand="right",
            input="springvr",
            springvr_launch=False,
            springvr_device_id=2,
        ),
        springvr_receiver=FakeReceiver([_frame(counter=1)]),
    )
    runtime.springvr_preflight = SpringVrPreflight(
        True, True, "driver=1", True, False, True, "ok", "abc"
    )

    runtime._poll_springvr(now=0.01, wall_now=1.0)

    assert not runtime.springvr_health.snapshot(1.0).complete
    assert runtime._springvr_can_arm()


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
    assert factory_calls == [("0.0.0.0", 7652)]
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
            springvr_retarget="calibrated",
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
        RuntimeConfig(
            hand="right", input="springvr", springvr_retarget="calibrated"
        ),
        springvr_receiver=FakeReceiver([
            _frame(counter=index, received_at=1.0 + index / 100.0, rotations=tuple(rotations))
            for index in range(1, 4)
        ]),
        springvr_launcher=launcher,
    )
    runtime._start_springvr()
    runtime.arbiter.arm(now=0.0)

    runtime._poll_springvr(now=0.01, wall_now=1.0)

    feedback = runtime._springvr_feedback(wall_now=1.0)
    assert feedback.calibration_ready
    assert feedback.command.values[0] == pytest.approx(127.5)


def test_auto_device_requires_three_consecutive_pose_frames_before_locking() -> None:
    receiver = FakeReceiver([_frame(counter=1, device_id=2)])
    runtime = OfficialRuntime(
        RuntimeConfig(input="springvr", springvr_launch=False),
        springvr_receiver=receiver,
    )
    runtime._poll_springvr(now=0.0, wall_now=1.0)
    assert runtime._springvr_active_device_id is None
    assert runtime.springvr_frame is None
    assert runtime.springvr_health.snapshot(1.0).valid == 0

    receiver.frames.extend([
        _frame(counter=2, received_at=1.01, device_id=2),
        _frame(counter=3, received_at=1.02, device_id=2),
    ])
    runtime._poll_springvr(now=0.02, wall_now=1.02)
    assert runtime._springvr_active_device_id == 2
    assert runtime.springvr_frame is not None
    assert runtime.springvr_health.snapshot(1.02).valid == 1


def test_auto_device_candidate_change_resets_confirmation_and_locked_stream_rejects_others() -> None:
    receiver = FakeReceiver([
        _frame(counter=1, device_id=2),
        _frame(counter=1, received_at=1.01, device_id=3),
        _frame(counter=2, received_at=1.02, device_id=3),
    ])
    runtime = OfficialRuntime(
        RuntimeConfig(input="springvr", springvr_launch=False),
        springvr_receiver=receiver,
    )
    runtime._poll_springvr(now=0.02, wall_now=1.02)
    assert runtime._springvr_active_device_id is None
    receiver.frames.extend([
        _frame(counter=3, received_at=1.03, device_id=3),
        _frame(counter=2, received_at=1.04, device_id=2),
    ])
    runtime._poll_springvr(now=0.04, wall_now=1.04)
    assert runtime._springvr_active_device_id == 3
    health = runtime.springvr_health.snapshot(1.04)
    assert health.valid == 1 and health.rejected == 1


def test_auto_device_coordinate_candidate_change_also_restarts_three_frame_confirmation() -> None:
    receiver = FakeReceiver([
        _frame(counter=1, coordinate_space="local"),
        _frame(counter=2, received_at=1.01, coordinate_space="world"),
        _frame(counter=3, received_at=1.02, coordinate_space="world"),
    ])
    runtime = OfficialRuntime(
        RuntimeConfig(input="springvr", springvr_launch=False),
        springvr_receiver=receiver,
    )
    runtime._poll_springvr(now=0.02, wall_now=1.02)
    assert runtime._springvr_active_device_id is None
    receiver.frames.append(
        _frame(counter=4, received_at=1.03, coordinate_space="world")
    )
    runtime._poll_springvr(now=0.03, wall_now=1.03)
    assert runtime._springvr_active_device_id == 2
    assert runtime._springvr_active_coordinate_space == "world"


def test_auto_device_confirmation_requires_sub_150ms_strictly_increasing_timestamps() -> None:
    receiver = FakeReceiver([
        _frame(counter=1, received_at=1.0),
        _frame(counter=2, received_at=2.0),
        _frame(counter=3, received_at=2.01),
    ])
    runtime = OfficialRuntime(
        RuntimeConfig(input="springvr", springvr_launch=False),
        springvr_receiver=receiver,
    )
    runtime._poll_springvr(now=0.0, wall_now=2.01)
    assert runtime._springvr_active_device_id is None

    receiver.frames.extend([
        _frame(counter=4, received_at=2.02),
        _frame(counter=5, received_at=2.03),
    ])
    runtime._poll_springvr(now=0.01, wall_now=2.03)
    assert runtime._springvr_active_device_id == 2


def test_auto_device_exact_150ms_gap_restarts_confirmation() -> None:
    receiver = FakeReceiver([
        _frame(counter=1, received_at=1.0),
        _frame(counter=2, received_at=1.15),
        _frame(counter=3, received_at=1.16),
    ])
    runtime = OfficialRuntime(
        RuntimeConfig(input="springvr", springvr_launch=False),
        springvr_receiver=receiver,
    )
    runtime._poll_springvr(now=0.0, wall_now=1.16)
    assert runtime._springvr_active_device_id is None
    receiver.frames.append(_frame(counter=4, received_at=1.17))
    runtime._poll_springvr(now=0.01, wall_now=1.17)
    assert runtime._springvr_active_device_id == 2


def test_auto_device_repeated_or_backward_time_restarts_candidate() -> None:
    receiver = FakeReceiver([
        _frame(counter=1, received_at=1.0),
        _frame(counter=2, received_at=1.0),
        _frame(counter=3, received_at=0.99),
        _frame(counter=4, received_at=1.01),
    ])
    runtime = OfficialRuntime(
        RuntimeConfig(input="springvr", springvr_launch=False),
        springvr_receiver=receiver,
    )
    runtime._poll_springvr(now=0.0, wall_now=1.01)
    assert runtime._springvr_active_device_id is None
    receiver.frames.extend([
        _frame(counter=5, received_at=1.02),
        _frame(counter=6, received_at=1.03),
    ])
    runtime._poll_springvr(now=0.01, wall_now=1.03)
    assert runtime._springvr_active_device_id == 2


def test_runtime_classifies_protocol_quaternion_decode_errors() -> None:
    class QuaternionErrorReceiver(FakeReceiver):
        def receive_once(self, *, timeout: float | None = None) -> SpringVrFrame:
            if not self.closed:
                self.closed = True
                raise ValueError("bone 13 quaternion norm is invalid")
            raise BlockingIOError

    runtime = OfficialRuntime(
        RuntimeConfig(input="springvr", springvr_launch=False),
        springvr_receiver=QuaternionErrorReceiver(),
    )
    runtime._poll_springvr(now=0.0, wall_now=1.0)
    assert runtime.springvr_health.snapshot(1.0).quaternion_errors == 1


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
            springvr_retarget="calibrated",
            springvr_device_id=2,
            springvr_calibration_path=calibration_path,
        ),
        springvr_receiver=FakeReceiver(),
        springvr_launcher=launcher,
    )

    runtime._start_springvr()

    assert runtime.springvr_calibration is None
    assert "fingerprint" in runtime.springvr_preflight.message.lower()


def test_mismatched_calibration_hand_fails_closed(tmp_path: Path) -> None:
    calibration_path = tmp_path / "device-2-right.json"
    _calibration(hand="left").save(calibration_path)
    launcher = FakeLauncher(
        SpringVrPreflight(True, True, "driver=1", True, False, False, "ok", "abc")
    )
    runtime = OfficialRuntime(
        RuntimeConfig(
            hand="right",
            input="springvr",
            springvr_retarget="calibrated",
            springvr_device_id=2,
            springvr_calibration_path=calibration_path,
        ),
        springvr_receiver=FakeReceiver(),
        springvr_launcher=launcher,
    )

    runtime._start_springvr()

    assert runtime.springvr_calibration is None
    assert runtime.springvr_retargeter is None
    assert "hand" in runtime.springvr_preflight.message.lower()


def test_recheck_with_new_sdk_invalidates_previously_loaded_calibration(
    tmp_path: Path,
) -> None:
    calibration_path = tmp_path / "device-2-right.json"
    _calibration(fingerprint="old-sdk").save(calibration_path)
    launcher = FakeLauncher(
        SpringVrPreflight(True, True, "driver=1", True, False, False, "ok", "old-sdk")
    )
    runtime = OfficialRuntime(
        RuntimeConfig(
            hand="right",
            input="springvr",
            springvr_retarget="calibrated",
            springvr_device_id=2,
            springvr_calibration_path=calibration_path,
        ),
        springvr_receiver=FakeReceiver(),
        springvr_launcher=launcher,
    )
    runtime._start_springvr()
    assert runtime.springvr_calibration is not None

    launcher.result = SpringVrPreflight(
        True, True, "driver=2", True, False, False, "ok", "new-sdk"
    )
    runtime._handle_springvr_action(SpringVrAction.LAUNCH_CHECK)
    runtime._handle_safety_event(SafetyEvent.ARM, now=0.0)

    assert runtime.springvr_calibration is None
    assert runtime.springvr_retargeter is None
    assert not runtime._springvr_feedback(wall_now=0.0).calibration_ready
    assert not runtime.arbiter.armed


@pytest.mark.parametrize(
    ("calibration", "frame", "error_text"),
    [
        (_calibration(device_id=3), _frame(device_id=2), "device"),
        (
            _calibration(coordinate_space="local"),
            SpringVrFrame(
                1.0,
                2,
                1,
                0,
                "world",
                ((0.0, 0.0, 0.0),) * 8,
                (0.0,) * 53,
                (IDENTITY,) * 48,
                1,
            ),
            "coordinate",
        ),
    ],
)
def test_first_auto_device_frame_rejects_mismatched_default_calibration(
    monkeypatch,
    tmp_path: Path,
    calibration: SpringVrCalibration,
    frame: SpringVrFrame,
    error_text: str,
) -> None:
    monkeypatch.setenv("LOCALAPPDATA", str(tmp_path))
    path = (
        tmp_path
        / "L20Control"
        / "springvr_calibration"
        / "device-2-right.json"
    )
    calibration.save(path)
    launcher = FakeLauncher(
        SpringVrPreflight(True, True, "driver=1", True, False, False, "ok", "abc")
    )
    runtime = OfficialRuntime(
        RuntimeConfig(
            hand="right", input="springvr", springvr_retarget="calibrated"
        ),
        springvr_receiver=FakeReceiver([
            replace(frame, counter=index, received_at=1.0 + index / 100.0)
            for index in range(1, 4)
        ]),
        springvr_launcher=launcher,
    )
    runtime._start_springvr()
    runtime.arbiter.arm(now=0.0)

    runtime._poll_springvr(now=0.01, wall_now=1.0)

    feedback = runtime._springvr_feedback(wall_now=1.0)
    assert runtime.springvr_calibration is None
    assert runtime.springvr_retargeter is None
    assert feedback.health.rejected >= 1
    assert error_text in feedback.health.last_error.lower()
    assert runtime.arbiter.tick(0.01).command == runtime.safe_command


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
            springvr_retarget="calibrated",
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
            _frame(counter=value, received_at=1.0 + value * 0.04)
            for value in range(counter, counter + count)
        )
        counter += count
        runtime._poll_springvr(
            now=counter / 1000.0,
            wall_now=1.0 + (counter - 1) * 0.04,
        )
        assert runtime.springvr_calibration_stage is None

    assert captures == [
        (CalibrationStage.OPEN, 30),
        (CalibrationStage.FIST, 30),
        (CalibrationStage.SIDE, 60),
    ]
    assert finished == [(2, "local", "abc")]
    assert runtime.springvr_calibration is not None
    assert target.is_file()
    saved = target.read_bytes()
    receiver.frames.extend(
        _frame(counter=value, received_at=1.0 + value / 1000.0)
        for value in range(counter, counter + 120)
    )
    runtime._poll_springvr(now=0.5, wall_now=1.5)
    assert len(captures) == 3
    assert len(finished) == 1
    assert target.read_bytes() == saved


def test_direct_open_zero_disarms_samples_one_second_and_applies_session_reference() -> None:
    receiver = FakeReceiver([_frame(counter=1, received_at=1.0)])
    runtime = OfficialRuntime(
        RuntimeConfig(
            hand="right",
            input="springvr",
            springvr_launch=False,
            springvr_device_id=2,
        ),
        springvr_receiver=receiver,
    )
    runtime.springvr_preflight = SpringVrPreflight(
        True, True, "driver=1", True, False, True, "ok", "abc"
    )
    runtime._poll_springvr(now=0.0, wall_now=1.0)
    runtime._handle_safety_event(SafetyEvent.ARM, now=0.01)
    assert runtime.arbiter.armed

    runtime._handle_springvr_action(SpringVrAction.CAPTURE_OPEN_ZERO, now=0.02)

    assert not runtime.arbiter.armed
    assert runtime._springvr_feedback(wall_now=1.0).zero_status == "capturing"
    for index in range(30):
        timestamp = 1.04 + index * 0.04
        receiver.frames.append(_frame(counter=index + 2, received_at=timestamp))
        runtime._poll_springvr(now=0.1 + index * 0.001, wall_now=timestamp)
    feedback = runtime._springvr_feedback(wall_now=2.2)

    assert runtime.springvr_direct_retargeter is not None
    assert runtime.springvr_direct_retargeter.neutral_source == "session_open_zero"
    assert feedback.zero_status == "session_open_zero"
    assert "applied" in feedback.zero_message
    assert not runtime.arbiter.armed


def test_direct_reset_zero_disarms_and_restores_sdk_default() -> None:
    runtime = OfficialRuntime(
        RuntimeConfig(input="springvr", springvr_launch=False),
        springvr_receiver=FakeReceiver(),
    )
    assert runtime.springvr_direct_retargeter is not None
    runtime.springvr_direct_retargeter.apply_open_zero(
        [_frame(counter=index + 1, received_at=1.0 + index * 0.04) for index in range(30)]
    )

    runtime._handle_springvr_action(SpringVrAction.RESET_DIRECT_ZERO, now=0.0)

    assert runtime.springvr_direct_retargeter.neutral_source == "sdk_default"
    feedback = runtime._springvr_feedback(wall_now=0.0)
    assert feedback.zero_status == "sdk_default"
    assert "restored" in feedback.zero_message
    assert not runtime.arbiter.armed


def test_thumb_confirmation_disarms_and_applies_after_open_zero() -> None:
    runtime = OfficialRuntime(
        RuntimeConfig(
            hand="right",
            input="springvr",
            springvr_launch=False,
            springvr_device_id=2,
        ),
        springvr_receiver=FakeReceiver(),
    )
    direct = runtime.springvr_direct_retargeter
    assert direct is not None
    direct.apply_open_zero(
        [_frame(counter=index + 1, received_at=1.0 + index * 0.04) for index in range(30)]
    )
    runtime.arbiter.arm(now=0.0)

    runtime._handle_springvr_action(
        SpringVrAction.CAPTURE_THUMB_OPPOSITION, now=0.01
    )

    assert not runtime.arbiter.armed
    assert runtime._springvr_feedback(wall_now=1.0).thumb_alignment_status == "capturing"
    rotations = list((IDENTITY,) * 48)
    rotations[18] = _axis_angle_y(0.7)
    runtime._capture_springvr_thumb_frames(
        [
            _frame(
                rotations=tuple(rotations),
                counter=100 + index,
                received_at=3.0 + index * 0.04,
            )
            for index in range(30)
        ]
    )
    feedback = runtime._springvr_feedback(wall_now=4.2)

    assert direct.thumb_alignment_source == "session_thumb_opposition"
    assert feedback.thumb_alignment_status == "session_thumb_opposition"
    assert "applied" in feedback.thumb_alignment_message
    assert not runtime.arbiter.armed


def test_thumb_confirmation_requires_open_zero_and_preserves_default_axis() -> None:
    runtime = OfficialRuntime(
        RuntimeConfig(input="springvr", springvr_launch=False),
        springvr_receiver=FakeReceiver(),
    )
    direct = runtime.springvr_direct_retargeter
    assert direct is not None
    previous = direct.thumb_opposition_axis

    runtime._handle_springvr_action(
        SpringVrAction.CAPTURE_THUMB_OPPOSITION, now=0.0
    )

    feedback = runtime._springvr_feedback(wall_now=0.0)
    assert not runtime._springvr_thumb_capturing
    assert direct.thumb_opposition_axis == previous
    assert "open zero" in feedback.thumb_alignment_message


def test_direct_open_zero_is_cancelled_without_replacing_reference_when_stream_stales() -> None:
    receiver = FakeReceiver([_frame(counter=1, received_at=1.0)])
    runtime = OfficialRuntime(
        RuntimeConfig(
            input="springvr",
            springvr_launch=False,
            springvr_device_id=2,
        ),
        springvr_receiver=receiver,
    )
    runtime._poll_springvr(now=0.0, wall_now=1.0)
    runtime._handle_springvr_action(SpringVrAction.CAPTURE_OPEN_ZERO, now=0.01)
    for index in range(5):
        timestamp = 1.04 + index * 0.04
        receiver.frames.append(_frame(counter=index + 2, received_at=timestamp))
        runtime._poll_springvr(now=0.02 + index * 0.001, wall_now=timestamp)

    runtime._poll_springvr(now=0.1, wall_now=1.40)
    feedback = runtime._springvr_feedback(wall_now=1.40)

    assert runtime.springvr_direct_retargeter is not None
    assert runtime.springvr_direct_retargeter.neutral_source == "sdk_default"
    assert not runtime._springvr_zero_capturing
    assert runtime._springvr_zero_samples == []
    assert feedback.zero_status == "sdk_default"
    assert "stale" in feedback.zero_message
    assert not runtime.arbiter.armed


def test_direct_zero_actions_are_rejected_in_calibrated_mode() -> None:
    runtime = OfficialRuntime(
        RuntimeConfig(
            input="springvr",
            springvr_launch=False,
            springvr_retarget="calibrated",
        ),
        springvr_receiver=FakeReceiver(),
    )

    runtime._handle_springvr_action(SpringVrAction.CAPTURE_OPEN_ZERO, now=0.0)

    feedback = runtime._springvr_feedback(wall_now=0.0)
    assert "direct mode only" in feedback.zero_message
    assert runtime.springvr_calibration_stage is None


def test_guided_calibration_samples_high_rate_stream_at_human_scale(monkeypatch) -> None:
    captures: list[tuple[CalibrationStage, tuple[SpringVrFrame, ...]]] = []

    class Session:
        def __init__(self, _hand, _presets):
            pass

        def capture(self, stage, frames):
            captures.append((stage, tuple(frames)))

    monkeypatch.setattr(runtime_module, "SpringVrCalibrationSession", Session)
    runtime = OfficialRuntime(
        RuntimeConfig(
            input="springvr",
            springvr_launch=False,
            springvr_retarget="calibrated",
        ),
        springvr_receiver=FakeReceiver(),
    )
    runtime._handle_springvr_action(SpringVrAction.CAPTURE_OPEN)

    runtime._capture_springvr_frames(
        [_frame(counter=index, received_at=1.0 + index / 400.0) for index in range(100)]
    )

    assert runtime.springvr_calibration_stage is CalibrationStage.OPEN
    assert len(runtime._springvr_calibration_samples) == 8
    assert captures == []

    runtime._capture_springvr_frames(
        [_frame(counter=index, received_at=1.0 + index / 400.0) for index in range(100, 500)]
    )

    assert runtime.springvr_calibration_stage is None
    assert len(captures) == 1
    stage, frames = captures[0]
    assert stage is CalibrationStage.OPEN
    assert len(frames) == 30
    assert frames[-1].received_at - frames[0].received_at >= 29 / 30.0


def test_guided_calibration_keeps_exact_30_hz_frames(monkeypatch) -> None:
    captures: list[tuple[SpringVrFrame, ...]] = []

    class Session:
        def __init__(self, _hand, _presets):
            pass

        def capture(self, _stage, frames):
            captures.append(tuple(frames))

    monkeypatch.setattr(runtime_module, "SpringVrCalibrationSession", Session)
    runtime = OfficialRuntime(
        RuntimeConfig(
            input="springvr",
            springvr_launch=False,
            springvr_retarget="calibrated",
        ),
        springvr_receiver=FakeReceiver(),
    )
    runtime._handle_springvr_action(SpringVrAction.CAPTURE_OPEN)

    runtime._capture_springvr_frames(
        [_frame(counter=index, received_at=1.0 + index / 30.0) for index in range(30)]
    )

    assert len(captures) == 1
    assert len(captures[0]) == 30


def test_guided_calibration_does_not_alias_31_hz_to_half_rate(monkeypatch) -> None:
    captures: list[tuple[SpringVrFrame, ...]] = []

    class Session:
        def __init__(self, _hand, _presets):
            pass

        def capture(self, _stage, frames):
            captures.append(tuple(frames))

    monkeypatch.setattr(runtime_module, "SpringVrCalibrationSession", Session)
    runtime = OfficialRuntime(
        RuntimeConfig(
            input="springvr",
            springvr_launch=False,
            springvr_retarget="calibrated",
        ),
        springvr_receiver=FakeReceiver(),
    )
    runtime._handle_springvr_action(SpringVrAction.CAPTURE_OPEN)

    runtime._capture_springvr_frames(
        [_frame(counter=index, received_at=1.0 + index / 31.0) for index in range(32)]
    )

    assert len(captures) == 1
    assert len(captures[0]) == 30
    assert captures[0][-1].received_at - captures[0][0].received_at >= 0.9


def test_guided_calibration_rejects_out_of_order_stage() -> None:
    runtime = OfficialRuntime(
        RuntimeConfig(
            input="springvr", springvr_launch=False, springvr_device_id=2
        ),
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
            springvr_retarget="calibrated",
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


def test_udp_receive_oserror_closes_old_receiver_and_check_rebinds() -> None:
    class BrokenReceiver(FakeReceiver):
        def receive_once(self, *, timeout: float | None = None) -> SpringVrFrame:
            raise OSError("port failed")

    broken = BrokenReceiver()
    replacement = FakeReceiver()
    calls: list[tuple[str, int]] = []

    def factory(host: str, port: int) -> FakeReceiver:
        calls.append((host, port))
        return replacement

    runtime = OfficialRuntime(
        RuntimeConfig(input="springvr", springvr_launch=False),
        springvr_receiver=broken,
        springvr_receiver_factory=factory,  # type: ignore[arg-type]
    )
    runtime.springvr_preflight = SpringVrPreflight(
        True, True, "driver=1", True, False, True, "old", "abc"
    )

    runtime._poll_springvr(now=0.0, wall_now=1.0)
    assert broken.closed
    assert runtime.springvr_receiver is None
    assert not runtime.springvr_preflight.udp_bound

    runtime._handle_springvr_action(SpringVrAction.CHECK_UDP)

    assert calls == [("0.0.0.0", 7652)]
    assert runtime.springvr_receiver is replacement
    assert runtime.springvr_preflight.udp_bound
    assert "port failed" not in runtime.springvr_preflight.message


def test_check_udp_always_closes_clears_and_rebinds_existing_receiver() -> None:
    old = FakeReceiver()
    replacement = FakeReceiver()
    calls: list[tuple[str, int]] = []

    def factory(host: str, port: int) -> FakeReceiver:
        calls.append((host, port))
        return replacement

    runtime = OfficialRuntime(
        RuntimeConfig(input="springvr", springvr_launch=False, springvr_device_id=2),
        springvr_receiver=old,
        springvr_receiver_factory=factory,  # type: ignore[arg-type]
    )
    runtime.springvr_preflight = SpringVrPreflight(
        True, True, "driver=1", True, False, True, "old", "abc"
    )
    runtime.springvr_frame = _frame(counter=8)
    runtime.springvr_health.accept(runtime.springvr_frame)
    runtime.arbiter.arm(now=0.0)

    runtime._handle_springvr_action(SpringVrAction.CHECK_UDP)

    assert old.closed and runtime.springvr_receiver is replacement
    assert calls == [("0.0.0.0", 7652)]
    assert runtime.springvr_preflight.udp_bound
    assert not runtime.arbiter.armed and runtime.arbiter.hold
    assert runtime.springvr_frame is None
    feedback = runtime._springvr_feedback(wall_now=1.0)
    assert not dict((name, ok) for name, ok, _detail in feedback.integrity_checks)["protocol"]
    assert "等待有效姿态帧" in runtime.springvr_preflight.message

    replacement.frames.append(_frame(counter=9, received_at=1.01))
    runtime._poll_springvr(now=0.01, wall_now=1.01)
    assert dict((name, ok) for name, ok, _detail in runtime._springvr_feedback(wall_now=1.01).integrity_checks)["protocol"]


def test_stale_stream_accepts_reset_counter_as_new_session_without_auto_arm() -> None:
    receiver = FakeReceiver([_frame(counter=1000, received_at=1.0)])
    runtime = OfficialRuntime(
        RuntimeConfig(
            input="springvr", springvr_launch=False, springvr_device_id=2
        ),
        springvr_receiver=receiver,
    )
    runtime.arbiter.arm(now=0.0)
    runtime._poll_springvr(now=0.0, wall_now=1.0)
    runtime._poll_springvr(now=0.2, wall_now=1.151)
    receiver.frames.extend(
        [_frame(counter=0, received_at=1.16), _frame(counter=1, received_at=1.17)]
    )

    runtime._poll_springvr(now=0.21, wall_now=1.17)

    feedback = runtime._springvr_feedback(wall_now=1.17)
    assert feedback.health.last_counter == 1
    assert feedback.health.valid == 3
    assert not feedback.health.stale
    assert not runtime.arbiter.armed


def test_local_source_sequence_controls_after_stale_vendor_counter_restart(
    tmp_path: Path,
) -> None:
    calibration_path = tmp_path / "device-2-right.json"
    _calibration().save(calibration_path)
    launcher = FakeLauncher(
        SpringVrPreflight(True, True, "driver=1", True, False, False, "ok", "abc")
    )
    receiver = FakeReceiver(
        [
            _frame(counter=998, received_at=1.0),
            _frame(
                counter=999,
                received_at=1.01,
                rotations=_moving_selected_rotations(0.1),
            ),
            _frame(
                counter=1000,
                received_at=1.011,
                rotations=_moving_selected_rotations(0.1),
            ),
            _frame(
                counter=1001,
                received_at=1.012,
                rotations=_moving_selected_rotations(0.1),
            ),
        ]
    )
    runtime = OfficialRuntime(
        RuntimeConfig(
            hand="right",
            input="springvr",
            springvr_retarget="calibrated",
            springvr_device_id=2,
            springvr_calibration_path=calibration_path,
        ),
        springvr_receiver=receiver,
        springvr_launcher=launcher,
    )
    runtime._start_springvr()
    runtime._poll_springvr(now=0.0, wall_now=1.01)
    runtime._handle_safety_event(SafetyEvent.ARM, now=0.01)
    assert runtime.arbiter.armed
    receiver.frames.append(
            _frame(
                counter=1002,
                received_at=1.04,
            rotations=_moving_selected_rotations(0.5),
        )
    )
    runtime._poll_springvr(now=0.02, wall_now=1.04)
    first = runtime.arbiter.tick(0.02).command
    assert first.values[0] == pytest.approx(127.5)

    runtime._poll_springvr(now=0.2, wall_now=1.171)
    receiver.frames.extend(
        [
            _frame(counter=0, received_at=1.18),
            _frame(
                counter=1,
                received_at=1.19,
                rotations=_moving_selected_rotations(0.2),
            ),
            _frame(
                counter=2,
                received_at=1.191,
                rotations=_moving_selected_rotations(0.2),
            ),
            _frame(
                counter=3,
                received_at=1.192,
                rotations=_moving_selected_rotations(0.2),
            ),
        ]
    )
    runtime._poll_springvr(now=0.21, wall_now=1.19)
    assert runtime.springvr_health.snapshot(1.192).last_counter == 3
    assert not runtime.arbiter.armed

    runtime._handle_safety_event(SafetyEvent.ARM, now=0.22)
    assert runtime.arbiter.armed
    receiver.frames.append(
        _frame(
            counter=4,
            received_at=1.23,
            rotations=_moving_selected_rotations(0.8),
        )
    )
    runtime._poll_springvr(now=0.23, wall_now=1.23)

    recovered = runtime.arbiter.tick(0.23).command
    assert recovered.values[0] == pytest.approx(51.0)
    assert recovered != first


def test_local_source_sequence_controls_across_vendor_uint32_wrap(
    tmp_path: Path,
) -> None:
    calibration_path = tmp_path / "device-2-right.json"
    _calibration().save(calibration_path)
    runtime = OfficialRuntime(
        RuntimeConfig(
            hand="right",
            input="springvr",
            springvr_retarget="calibrated",
            springvr_device_id=2,
            springvr_calibration_path=calibration_path,
        ),
        springvr_receiver=FakeReceiver(
                [
                    _frame(counter=0xFFFFFFFC, received_at=1.0),
                    _frame(
                        counter=0xFFFFFFFD,
                        received_at=1.01,
                        rotations=_moving_selected_rotations(0.1),
                    ),
                    _frame(
                        counter=0xFFFFFFFE,
                        received_at=1.011,
                        rotations=_moving_selected_rotations(0.1),
                    ),
                    _frame(
                        counter=0xFFFFFFFF,
                        received_at=1.012,
                        rotations=_moving_selected_rotations(0.1),
                    ),
            ]
        ),
        springvr_launcher=FakeLauncher(
            SpringVrPreflight(True, True, "driver=1", True, False, False, "ok", "abc")
        ),
    )
    runtime._start_springvr()
    receiver = runtime.springvr_receiver
    assert isinstance(receiver, FakeReceiver)
    runtime._poll_springvr(now=0.0, wall_now=1.01)
    runtime._handle_safety_event(SafetyEvent.ARM, now=0.01)
    receiver.frames.append(
        _frame(
                counter=0,
                received_at=1.04,
            rotations=_moving_selected_rotations(0.5),
        )
    )
    runtime._poll_springvr(now=0.02, wall_now=1.04)
    before_wrap = runtime.arbiter.tick(0.02).command
    receiver.frames.append(
        _frame(
            counter=1,
            received_at=1.06,
            rotations=_moving_selected_rotations(0.8),
        )
    )

    runtime._poll_springvr(now=0.03, wall_now=1.06)

    after_wrap = runtime.arbiter.tick(0.03).command
    assert runtime.springvr_health.snapshot(1.06).last_counter == 1
    assert before_wrap.values[0] == pytest.approx(127.5)
    assert after_wrap.values[0] == pytest.approx(51.0)


def test_stale_transition_discards_partial_calibration_samples(monkeypatch) -> None:
    captures: list[tuple[CalibrationStage, int]] = []

    class Session:
        def __init__(self, _hand, _presets):
            pass

        def capture(self, stage, frames):
            captures.append((stage, len(frames)))

    monkeypatch.setattr(runtime_module, "SpringVrCalibrationSession", Session)
    receiver = FakeReceiver(
        [
            _frame(counter=value, received_at=1.0 + value * 0.04)
            for value in range(1, 21)
        ]
    )
    runtime = OfficialRuntime(
        RuntimeConfig(
            input="springvr",
            springvr_launch=False,
            springvr_device_id=2,
            springvr_retarget="calibrated",
        ),
        springvr_receiver=receiver,
    )
    runtime._handle_springvr_action(SpringVrAction.CAPTURE_OPEN)
    runtime._poll_springvr(now=0.02, wall_now=1.8)
    assert len(runtime._springvr_calibration_samples) == 20

    runtime._poll_springvr(now=0.2, wall_now=1.951)
    assert runtime.springvr_calibration_stage is CalibrationStage.OPEN
    assert runtime._springvr_calibration_samples == []
    runtime._capture_springvr_frames(
        [_frame(counter=value, received_at=2.0 + value * 0.04) for value in range(29)]
    )
    assert captures == []
    runtime._capture_springvr_frames(
        [_frame(counter=29, received_at=2.0 + 29 * 0.04)]
    )

    assert captures == [(CalibrationStage.OPEN, 30)]


def test_dashboard_start_failure_closes_bound_springvr_receiver() -> None:
    receiver = FakeReceiver()
    backend = RecordingBackend()
    runtime = OfficialRuntime(
        RuntimeConfig(input="springvr", springvr_launch=False),
        springvr_receiver=receiver,
        backend=backend,  # type: ignore[arg-type]
    )

    def fail_dashboard() -> None:
        raise RuntimeError("dashboard startup failed")

    runtime._start_dashboard = fail_dashboard  # type: ignore[method-assign]
    with pytest.raises(RuntimeError, match="dashboard startup failed"):
        runtime.run(max_frames=1)

    assert receiver.closed
    assert runtime.springvr_receiver is None


def test_backend_load_failure_closes_springvr_receiver() -> None:
    class LoadFailureBackend(RecordingBackend):
        def load(self) -> None:
            raise RuntimeError("backend load failed")

    receiver = FakeReceiver()
    runtime = OfficialRuntime(
        RuntimeConfig(input="springvr", springvr_launch=False),
        springvr_receiver=receiver,
        backend=LoadFailureBackend(),  # type: ignore[arg-type]
    )

    with pytest.raises(RuntimeError, match="backend load failed"):
        runtime.run(max_frames=1)

    assert receiver.closed
    assert runtime.springvr_receiver is None


def test_cleanup_failures_do_not_mask_primary_error_or_stop_later_cleanup() -> None:
    calls: list[str] = []

    class LoadFailureBackend(RecordingBackend):
        def load(self) -> None:
            raise RuntimeError("primary startup failure")

        def shutdown(self) -> None:
            calls.append("backend.shutdown")

    class CloseFailureReceiver(FakeReceiver):
        def close(self) -> None:
            calls.append("receiver.close")
            self.closed = True
            raise OSError("receiver cleanup failed")

    class CleanupQueue:
        def __init__(self, name: str, *, fail_close: bool = False) -> None:
            self.name = name
            self.fail_close = fail_close

        def close(self) -> None:
            calls.append(f"{self.name}.close")
            if self.fail_close:
                raise OSError(f"{self.name} close failed")

        def cancel_join_thread(self) -> None:
            calls.append(f"{self.name}.cancel")

    runtime = OfficialRuntime(
        RuntimeConfig(input="springvr", springvr_launch=False),
        springvr_receiver=CloseFailureReceiver(),
        backend=LoadFailureBackend(),  # type: ignore[arg-type]
    )
    queues = [CleanupQueue(f"queue{index}", fail_close=index == 0) for index in range(5)]
    runtime.queues = RuntimeQueues(queues[0], queues[1], queues[2], queues[3])
    runtime.camera_queue = queues[4]
    runtime._shutdown_camera = lambda: calls.append("camera.shutdown") or (None, False)  # type: ignore[method-assign]
    runtime._shutdown_dashboard = lambda: calls.append("dashboard.shutdown") or (None, False)  # type: ignore[method-assign]

    with pytest.raises(RuntimeError, match="primary startup failure"):
        runtime.run(max_frames=1)

    assert runtime.springvr_receiver is None
    assert calls[:4] == [
        "receiver.close", "camera.shutdown", "backend.shutdown", "dashboard.shutdown"
    ]
    for index in range(5):
        assert f"queue{index}.close" in calls
        assert f"queue{index}.cancel" in calls


def test_first_cleanup_error_is_raised_after_successful_run_cleanup_finishes() -> None:
    calls: list[str] = []

    class CloseFailureReceiver(FakeReceiver):
        def close(self) -> None:
            self.closed = True
            raise OSError("first cleanup failure")

    class TrackingBackend(RecordingBackend):
        def shutdown(self) -> None:
            calls.append("backend.shutdown")

    runtime = OfficialRuntime(
        RuntimeConfig(input="springvr", springvr_launch=False),
        springvr_receiver=CloseFailureReceiver(),
        backend=TrackingBackend(),  # type: ignore[arg-type]
    )
    runtime._shutdown_dashboard = lambda: calls.append("dashboard.shutdown") or (None, False)  # type: ignore[method-assign]

    with pytest.raises(OSError, match="first cleanup failure"):
        runtime.run(max_frames=1)

    assert runtime.springvr_receiver is None
    assert calls == ["backend.shutdown", "dashboard.shutdown"]


@pytest.mark.parametrize("preflight_succeeds", [True, False])
def test_launch_recheck_always_disarms_and_requires_a_new_explicit_arm(
    tmp_path: Path, preflight_succeeds: bool
) -> None:
    path = tmp_path / "calibration.json"
    _calibration().save(path)
    ready = SpringVrPreflight(
        True, True, "driver=1", True, False, False, "ready", "abc"
    )
    failed = SpringVrPreflight(
        False, False, "", False, False, False, "preflight failed", ""
    )
    launcher = FakeLauncher(ready)
    receiver = FakeReceiver([
        _frame(counter=1, received_at=1.0),
        _frame(counter=2, received_at=1.01, rotations=_moving_selected_rotations(0.1)),
        _frame(counter=3, received_at=1.02, rotations=_moving_selected_rotations(0.1)),
        _frame(counter=4, received_at=1.03, rotations=_moving_selected_rotations(0.1)),
    ])
    backend = RecordingBackend()
    runtime = OfficialRuntime(
        RuntimeConfig(
            input="springvr", springvr_device_id=2,
            springvr_retarget="calibrated",
            springvr_calibration_path=path,
        ),
        springvr_receiver=receiver,
        springvr_launcher=launcher,
        backend=backend,  # type: ignore[arg-type]
    )
    runtime._start_springvr()
    runtime._poll_springvr(now=0.0, wall_now=1.03)
    runtime._handle_safety_event(SafetyEvent.ARM, now=0.01)
    assert runtime.arbiter.armed

    launcher.result = ready if preflight_succeeds else failed
    runtime._handle_springvr_action(SpringVrAction.LAUNCH_CHECK, now=0.02)
    assert not runtime.arbiter.armed
    assert runtime.arbiter.hold

    before = runtime.arbiter.last_command
    receiver.frames.append(
        _frame(counter=5, received_at=1.04, rotations=_moving_selected_rotations(0.2))
    )
    runtime._poll_springvr(now=0.03, wall_now=1.04)
    decision = runtime.arbiter.tick(0.03)
    if decision.hold:
        backend.hold()
    else:
        backend.command(runtime.mapper.to_q21(decision.command))
    assert decision.hold and not decision.armed
    assert runtime.arbiter.last_command == before
    assert backend.commands == []

    if not preflight_succeeds:
        launcher.result = ready
        runtime._handle_springvr_action(SpringVrAction.LAUNCH_CHECK, now=0.04)
        assert not runtime.arbiter.armed
    runtime._handle_safety_event(SafetyEvent.ARM, now=0.05)
    assert runtime.arbiter.armed
    receiver.frames.append(
        _frame(counter=6, received_at=1.06, rotations=_moving_selected_rotations(0.3))
    )
    runtime._poll_springvr(now=0.06, wall_now=1.06)
    recovered = runtime.arbiter.tick(0.06)
    assert recovered.armed and not recovered.hold
    assert runtime.arbiter.last_command != before
