from __future__ import annotations

from dataclasses import FrozenInstanceError
from types import SimpleNamespace

import pytest

import l20_official.runtime as runtime_module
from l20_official.frames import RuntimeSnapshot, SafetyEvent
from l20_official.pico_protocol import PicoHandFrame
from l20_official.pico_retargeting import PicoHandRetargeter
from l20_official.runtime import OfficialRuntime, RuntimeConfig

from .pico_packets import anatomical_hand, make_pico_frame


class FakePicoReceiver:
    def __init__(self, items: list[object] | None = None) -> None:
        self.items = list(items or [])
        self.closed = False
        self.address = ("0.0.0.0", 15030)

    def receive_once(self, *, timeout: float | None = None) -> PicoHandFrame | None:
        assert timeout == 0.0
        if not self.items:
            raise BlockingIOError
        item = self.items.pop(0)
        if isinstance(item, BaseException):
            raise item
        assert item is None or isinstance(item, PicoHandFrame)
        return item

    def close(self) -> None:
        self.closed = True


class RecordingBackend:
    backend_name = "recording"
    time_step = 0.002
    model = None
    data = None

    def __init__(self) -> None:
        self.position_kp = 10.0
        self.joint_damping = 0.8
        self.holds = 0
        self.commands: list[dict[str, float]] = []
        self.steps = 0
        self.shutdown_calls = 0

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
        self.shutdown_calls += 1


def pico_runtime(
    receiver: FakePicoReceiver,
    *,
    hand: str = "right",
    auto_arm: bool = True,
) -> OfficialRuntime:
    return OfficialRuntime(
        RuntimeConfig(hand=hand, input="pico", pico_auto_arm=auto_arm),
        pico_receiver=receiver,  # type: ignore[arg-type]
    )


def test_pico_runtime_binds_only_its_receiver_and_cleans_it_up() -> None:
    receiver = FakePicoReceiver()
    calls: list[tuple[str, int]] = []

    def factory(host: str, port: int) -> FakePicoReceiver:
        calls.append((host, port))
        return receiver

    runtime = OfficialRuntime(
        RuntimeConfig(input="pico", pico_auto_arm=False),
        backend=RecordingBackend(),  # type: ignore[arg-type]
        camera_target=lambda *_args: pytest.fail("PICO started camera/WSL worker"),
        pico_receiver_factory=factory,  # type: ignore[arg-type]
    )

    result = runtime.run(max_frames=1)

    assert calls == [("0.0.0.0", 15030)]
    assert receiver.closed and runtime.pico_receiver is None
    assert runtime.camera_process is None
    assert runtime.springvr_receiver is None
    assert runtime.springvr_launcher is None
    assert runtime.glove_receiver is None
    assert result.hardware_output_enabled is False


def test_non_pico_runtime_never_constructs_a_pico_receiver() -> None:
    def forbidden_factory(_host: str, _port: int) -> FakePicoReceiver:
        raise AssertionError("non-PICO mode attempted to bind PICO UDP")

    runtime = OfficialRuntime(
        RuntimeConfig(input="manual"),
        backend=RecordingBackend(),  # type: ignore[arg-type]
        pico_receiver_factory=forbidden_factory,  # type: ignore[arg-type]
    )

    runtime.run(max_frames=1)

    assert runtime.pico_receiver is None


def test_poll_pico_drains_to_newest_valid_selected_hand_and_auto_arms() -> None:
    first = anatomical_hand(sequence=1, received_at=10.0)
    newest = anatomical_hand(
        sequence=2,
        received_at=10.01,
        curls={"index": 0.5},
    )
    runtime = pico_runtime(FakePicoReceiver([None, first, newest]))

    runtime._poll_pico(now=0.02, wall_now=10.01)

    expected = PicoHandRetargeter("right").map(newest)
    decision = runtime.arbiter.tick(0.02)
    assert decision.armed and not decision.hold
    assert decision.command == expected.command
    assert runtime.pico_frame is newest
    assert runtime.pico_health.snapshot(10.01).valid == 2


def test_pico_runtime_continues_driving_across_vendor_uint32_wrap() -> None:
    receiver = FakePicoReceiver(
        [anatomical_hand(sequence=0xFFFFFFFF, received_at=10.0)]
    )
    runtime = pico_runtime(receiver)
    runtime._poll_pico(now=0.0, wall_now=10.0)
    before = runtime.arbiter.last_command

    receiver.items.append(
        anatomical_hand(
            sequence=0,
            received_at=10.01,
            curls={"index": 0.5},
        )
    )
    runtime._poll_pico(now=0.01, wall_now=10.01)

    assert runtime.pico_health.snapshot(10.01).last_sequence == 0
    assert runtime.arbiter.last_command != before


def test_wrong_hand_is_filtered_without_consuming_first_valid_auto_arm() -> None:
    receiver = FakePicoReceiver(
        [anatomical_hand("left", sequence=1, received_at=10.0)]
    )
    runtime = pico_runtime(receiver)

    runtime._poll_pico(now=0.0, wall_now=10.0)

    assert not runtime.arbiter.armed
    assert runtime.pico_health.snapshot(10.0).rejected == 1
    receiver.items.append(anatomical_hand(sequence=1, received_at=10.01))
    runtime._poll_pico(now=0.01, wall_now=10.01)
    assert runtime.arbiter.armed


def test_initial_untracked_frame_preserves_first_valid_auto_arm_wait() -> None:
    receiver = FakePicoReceiver(
        [
            make_pico_frame(
                sequence=1,
                tracked=False,
                joint_mask=0,
                received_at=10.0,
            )
        ]
    )
    runtime = pico_runtime(receiver)

    runtime._poll_pico(now=0.0, wall_now=10.0)

    assert not runtime.arbiter.armed
    receiver.items.append(anatomical_hand(sequence=2, received_at=10.01))
    runtime._poll_pico(now=0.01, wall_now=10.01)
    assert runtime.arbiter.armed


def test_rejected_sequence_before_first_tracked_frame_cancels_auto_arm() -> None:
    receiver = FakePicoReceiver(
        [
            make_pico_frame(
                sequence=5,
                tracked=False,
                joint_mask=0,
                received_at=10.0,
            ),
            make_pico_frame(
                sequence=5,
                tracked=False,
                joint_mask=0,
                received_at=10.01,
            ),
            anatomical_hand(sequence=6, received_at=10.02),
        ]
    )
    runtime = pico_runtime(receiver)

    runtime._poll_pico(now=0.02, wall_now=10.02)

    health = runtime.pico_health.snapshot(10.02)
    decision = runtime.arbiter.tick(0.02)
    assert health.rejected == 1 and health.out_of_order == 1
    assert decision.hold and not decision.armed
    assert decision.command == runtime.safe_command


def test_pico_runtime_arm_cannot_bypass_manual_hold() -> None:
    receiver = FakePicoReceiver([anatomical_hand(sequence=1, received_at=10.0)])
    runtime = pico_runtime(receiver)
    runtime._poll_pico(now=0.0, wall_now=10.0)
    initial_command = runtime.arbiter.last_command

    runtime._handle_safety_event(SafetyEvent.HOLD, now=0.01)
    runtime._handle_safety_event(SafetyEvent.ARM, now=0.02)
    receiver.items.append(
        anatomical_hand(sequence=2, received_at=10.01, curls={"index": 0.5})
    )
    runtime._poll_pico(now=0.03, wall_now=10.01)

    held = runtime.arbiter.tick(0.03)
    assert held.armed and held.hold
    assert not held.emit
    assert held.command == initial_command

    runtime._handle_safety_event(SafetyEvent.RESUME, now=0.04)
    receiver.items.append(
        anatomical_hand(sequence=3, received_at=10.02, curls={"index": 0.8})
    )
    runtime._poll_pico(now=0.05, wall_now=10.02)

    resumed = runtime.arbiter.tick(0.05)
    assert resumed.armed and not resumed.hold
    assert resumed.command != initial_command


def test_no_pico_auto_arm_requires_manual_arm_before_mapping_can_drive() -> None:
    frame = anatomical_hand(sequence=1, received_at=10.0, curls={"index": 0.5})
    receiver = FakePicoReceiver([frame])
    runtime = pico_runtime(receiver, auto_arm=False)

    runtime._poll_pico(now=0.0, wall_now=10.0)

    assert not runtime.arbiter.armed
    assert runtime.arbiter.last_command == runtime.safe_command
    runtime._handle_safety_event(SafetyEvent.ARM, now=0.01)
    receiver.items.append(
        anatomical_hand(sequence=2, received_at=10.01, curls={"index": 0.5})
    )
    runtime._poll_pico(now=0.02, wall_now=10.01)
    assert runtime.arbiter.last_command != runtime.safe_command


def test_tracking_loss_after_valid_frame_disarms_without_auto_rearming() -> None:
    receiver = FakePicoReceiver([anatomical_hand(sequence=1, received_at=10.0)])
    runtime = pico_runtime(receiver)
    runtime._poll_pico(now=0.0, wall_now=10.0)
    assert runtime.arbiter.armed

    receiver.items.append(
        make_pico_frame(
            sequence=2,
            tracked=False,
            joint_mask=0,
            received_at=10.01,
        )
    )
    runtime._poll_pico(now=0.01, wall_now=10.01)

    decision = runtime.arbiter.tick(0.01)
    assert decision.hold and not decision.armed
    receiver.items.append(anatomical_hand(sequence=3, received_at=10.02))
    runtime._poll_pico(now=0.02, wall_now=10.02)
    assert not runtime.arbiter.armed


@pytest.mark.parametrize(
    "failure",
    [
        ValueError("malformed PICO datagram"),
        make_pico_frame(sequence=2, received_at=10.01),
    ],
    ids=("decode", "mapping"),
)
def test_protocol_or_mapping_error_disarms_and_permanently_cancels_auto_arm(
    failure: object,
) -> None:
    receiver = FakePicoReceiver([anatomical_hand(sequence=1, received_at=10.0)])
    runtime = pico_runtime(receiver)
    runtime._poll_pico(now=0.0, wall_now=10.0)
    assert runtime.arbiter.armed

    receiver.items.append(failure)
    runtime._poll_pico(now=0.01, wall_now=10.01)

    health = runtime.pico_health.snapshot(10.01)
    assert health.rejected == 1
    assert not runtime.arbiter.armed and runtime.arbiter.hold
    receiver.items.append(anatomical_hand(sequence=3, received_at=10.02))
    runtime._poll_pico(now=0.02, wall_now=10.02)
    assert not runtime.arbiter.armed


def test_pico_watchdog_uses_local_receive_time_and_disarms_at_150ms() -> None:
    runtime = pico_runtime(
        FakePicoReceiver([anatomical_hand(sequence=1, received_at=10.0)])
    )
    runtime._poll_pico(now=0.0, wall_now=10.0)
    assert runtime.arbiter.armed

    runtime._poll_pico(now=0.01, wall_now=10.150)

    decision = runtime.arbiter.tick(0.01)
    assert decision.hold and not decision.armed
    assert runtime.pico_health.snapshot(10.150).stale


def test_stale_first_valid_frame_never_auto_arms_or_drives() -> None:
    runtime = pico_runtime(
        FakePicoReceiver([anatomical_hand(sequence=1, received_at=10.0)])
    )

    runtime._poll_pico(now=0.0, wall_now=10.151)

    decision = runtime.arbiter.tick(0.0)
    assert decision.hold and not decision.armed
    assert decision.command == runtime.safe_command


def test_manual_arm_is_rejected_while_pico_stream_remains_stale() -> None:
    runtime = pico_runtime(
        FakePicoReceiver([anatomical_hand(sequence=1, received_at=10.0)])
    )
    runtime._poll_pico(now=0.0, wall_now=10.0)
    runtime._poll_pico(now=0.01, wall_now=10.150)
    assert not runtime.arbiter.armed

    runtime._handle_safety_event(SafetyEvent.ARM, now=0.02)

    decision = runtime.arbiter.tick(0.02)
    assert decision.hold and not decision.armed


@pytest.mark.parametrize("failure", ["tracking", "mapping"])
def test_manual_arm_is_rejected_until_pico_tracking_and_mapping_recover(
    failure: str,
) -> None:
    receiver = FakePicoReceiver([anatomical_hand(sequence=1, received_at=10.0)])
    runtime = pico_runtime(receiver)
    runtime._poll_pico(now=0.0, wall_now=10.0)
    if failure == "tracking":
        receiver.items.append(
            make_pico_frame(
                sequence=2,
                tracked=False,
                joint_mask=0,
                received_at=10.01,
            )
        )
    else:
        receiver.items.append(make_pico_frame(sequence=2, received_at=10.01))
    runtime._poll_pico(now=0.01, wall_now=10.01)
    assert not runtime.arbiter.armed

    runtime._handle_safety_event(SafetyEvent.ARM, now=0.02)

    assert not runtime.arbiter.armed and runtime.arbiter.hold
    receiver.items.append(anatomical_hand(sequence=3, received_at=10.02))
    runtime._poll_pico(now=0.03, wall_now=10.02)
    assert not runtime.arbiter.armed
    runtime._handle_safety_event(SafetyEvent.ARM, now=0.04)
    assert runtime.arbiter.armed and not runtime.arbiter.hold


@pytest.mark.parametrize(
    "events",
    [
        (SafetyEvent.HOLD,),
        (SafetyEvent.DISARM,),
        (SafetyEvent.ESTOP,),
        (SafetyEvent.ESTOP, SafetyEvent.RESET_ESTOP),
    ],
)
def test_manual_safety_events_cancel_pending_pico_auto_arm(events) -> None:
    receiver = FakePicoReceiver()
    runtime = pico_runtime(receiver)
    for event in events:
        runtime._handle_safety_event(event, now=0.0)

    receiver.items.append(anatomical_hand(sequence=1, received_at=10.0))
    runtime._poll_pico(now=0.01, wall_now=10.0)

    decision = runtime.arbiter.tick(0.01)
    assert not decision.armed
    assert decision.hold


def test_estop_rejects_pico_frames_and_reset_does_not_restore_auto_arm() -> None:
    receiver = FakePicoReceiver()
    runtime = pico_runtime(receiver)
    runtime._handle_safety_event(SafetyEvent.ESTOP, now=0.0)
    receiver.items.append(anatomical_hand(sequence=1, received_at=10.0))
    runtime._poll_pico(now=0.01, wall_now=10.0)
    assert runtime.arbiter.estopped and not runtime.arbiter.armed

    runtime._handle_safety_event(SafetyEvent.RESET_ESTOP, now=0.02)
    receiver.items.append(anatomical_hand(sequence=2, received_at=10.01))
    runtime._poll_pico(now=0.03, wall_now=10.01)
    assert not runtime.arbiter.estopped
    assert not runtime.arbiter.armed
    assert runtime.arbiter.hold


def test_pico_receive_oserror_closes_receiver_and_disarms() -> None:
    receiver = FakePicoReceiver([anatomical_hand(sequence=1, received_at=10.0)])
    runtime = pico_runtime(receiver)
    runtime._poll_pico(now=0.0, wall_now=10.0)
    assert runtime.arbiter.armed

    receiver.items.append(OSError("network failed"))
    runtime._poll_pico(now=0.01, wall_now=10.01)

    assert receiver.closed
    assert runtime.pico_receiver is None
    assert not runtime.arbiter.armed and runtime.arbiter.hold
    assert "network failed" in runtime.pico_health.snapshot(10.01).last_error


def test_runtime_snapshot_publishes_immutable_pico_feedback(monkeypatch) -> None:
    snapshots: list[RuntimeSnapshot] = []
    monkeypatch.setattr(
        runtime_module,
        "_publish_latest",
        lambda _channel, value: snapshots.append(value)
        if isinstance(value, RuntimeSnapshot)
        else None,
    )
    runtime = OfficialRuntime(
        RuntimeConfig(input="pico", pico_auto_arm=True),
        backend=RecordingBackend(),  # type: ignore[arg-type]
        pico_receiver=FakePicoReceiver(
            [anatomical_hand(sequence=1, received_at=10.0)]
        ),  # type: ignore[arg-type]
        pico_clock=lambda: 10.0,
    )

    runtime.run(max_frames=1)

    feedback = snapshots[-1].pico
    assert feedback is not None
    assert feedback.frame is not None and feedback.frame.sequence == 1
    assert feedback.health.valid == 1
    assert len(feedback.command.values) == 20
    assert len(feedback.target_q16) == 16
    assert len(feedback.joint_metrics) == 16
    with pytest.raises(FrozenInstanceError):
        feedback.selected_hand = "left"
