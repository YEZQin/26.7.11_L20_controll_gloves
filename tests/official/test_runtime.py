from __future__ import annotations

from pathlib import Path
from queue import Queue

import numpy as np
import pytest

from l20_official.runtime import (
    CAMERA_COMMAND_SMOOTHING_RATE,
    DEFAULT_COMMAND_SMOOTHING_RATE,
    PICO_COMMAND_SMOOTHING_RATE,
    SPRINGVR_COMMAND_SMOOTHING_RATE,
    OfficialRuntime,
    RuntimeConfig,
    RuntimeQueues,
)
from l20_official.camera_frames import CameraDiagnostics, CameraDisplayFrame
from l20_official.camera_teleop import CameraWorkerUpdate
from l20_official.dashboard_model import DashboardState
from l20_official.frames import SafetyEvent, SourceFrame
from l20_official.protocol import OfficialCommand20


def short_dashboard(_queues, _state) -> int:
    return 0


def test_headless_manual_runtime_drives_sdk_urdf_mapping() -> None:
    runtime = OfficialRuntime(RuntimeConfig(hand="right", gui=False, input="manual", tactile="simulated"))
    result = runtime.run(max_frames=50)
    assert result.frames == 50
    assert result.mapping_profile == "sdk_urdf"
    assert result.hardware_output_enabled is False
    assert result.backend == "mujoco"


def test_runtime_reaps_dashboard_process() -> None:
    runtime = OfficialRuntime(
        RuntimeConfig(hand="left", gui=True, viewer=False), dashboard_target=short_dashboard
    )
    result = runtime.run(max_frames=20)
    assert result.dashboard_exitcode == 0
    assert not result.dashboard_alive


def test_runtime_rejects_hardware_or_invalid_source() -> None:
    try:
        RuntimeConfig(hand="right", input="can")
    except ValueError as exc:
        assert "input" in str(exc)
    else:
        raise AssertionError("hardware input/output mode must not exist")


def test_pico_runtime_config_uses_official_udp_defaults() -> None:
    config = RuntimeConfig(hand="right", input="pico")

    assert (config.pico_host, config.pico_port) == ("0.0.0.0", 15030)
    assert config.pico_auto_arm


@pytest.mark.parametrize("port", [-1, 65536])
def test_pico_runtime_config_rejects_invalid_udp_port(port: int) -> None:
    with pytest.raises(ValueError, match="pico_port"):
        RuntimeConfig(input="pico", pico_port=port)


def test_dashboard_state_accepts_pico_input_mode() -> None:
    assert DashboardState.initial("right", input_mode="pico").input_mode == "pico"


def test_glove_replay_drives_last_recorded_raw_command() -> None:
    path = Path(__file__).parents[2] / "data" / "glove_sample.jsonl"
    runtime = OfficialRuntime(
        RuntimeConfig(hand="left", input="replay", replay_path=path, tactile="simulated")
    )
    result = runtime.run(max_frames=3)
    assert result.final_command.values[0] == 40
    assert result.final_command.values[19] == 20


def test_tactile_replay_configuration_requires_sample_path() -> None:
    path = Path(__file__).parents[2] / "data" / "tactile_sample.jsonl"
    config = RuntimeConfig(hand="right", tactile="replay", tactile_replay_path=path)
    assert config.tactile_replay_path == path


def test_camera_runtime_ingests_worker_command_at_runtime_clock() -> None:
    runtime = OfficialRuntime(
        RuntimeConfig(hand="right", input="camera", camera_auto_arm=True),
        camera_target=lambda *_args: None,
    )
    runtime.camera_queue = Queue(maxsize=1)
    assert not runtime.arbiter.armed
    diagnostics = CameraDiagnostics("camera:0", "TRACKING", True, 30, 30, 30, 4, "right", 0.9)
    wanted = OfficialCommand20.from_values([20] * 20)
    runtime.camera_queue.put(
        CameraWorkerUpdate(SourceFrame(1000.0, 3, "camera", "right", wanted), None, diagnostics)
    )
    runtime._poll_camera(now=0.02)
    assert runtime.camera_updates == 1
    assert runtime.arbiter.armed
    assert runtime.arbiter.tick(0.02).command == wanted


def test_camera_runtime_uses_low_latency_smoothing_without_changing_manual_mode() -> None:
    camera = OfficialRuntime(
        RuntimeConfig(hand="right", input="camera"),
        camera_target=lambda *_args: None,
    )
    manual = OfficialRuntime(RuntimeConfig(hand="right", input="manual"))

    assert CAMERA_COMMAND_SMOOTHING_RATE == 3000.0
    assert DEFAULT_COMMAND_SMOOTHING_RATE == 600.0
    assert camera.smoother.max_delta_per_second == CAMERA_COMMAND_SMOOTHING_RATE
    assert manual.smoother.max_delta_per_second == DEFAULT_COMMAND_SMOOTHING_RATE

    target = OfficialCommand20.from_values([0] * 20)
    for _ in range(43):
        response = camera.smoother.apply(target, dt=0.002)
    assert response == target


def test_springvr_uses_fast_smoothing_and_backend_dynamics() -> None:
    springvr = OfficialRuntime(
        RuntimeConfig(hand="right", input="springvr"),
        camera_target=lambda *_args: None,
    )

    assert SPRINGVR_COMMAND_SMOOTHING_RATE == 6000.0
    assert springvr.smoother.max_delta_per_second == SPRINGVR_COMMAND_SMOOTHING_RATE
    assert springvr.backend.position_kp == 20.0
    assert springvr.backend.joint_damping == 0.7

    target = OfficialCommand20.from_values([0] * 20)
    for _ in range(21):
        response = springvr.smoother.apply(target, dt=0.002)
    assert response != target
    response = springvr.smoother.apply(target, dt=0.002)
    assert response == target


def test_pico_uses_low_latency_smoothing_without_springvr_backend_dynamics() -> None:
    pico = OfficialRuntime(RuntimeConfig(hand="right", input="pico"))

    assert PICO_COMMAND_SMOOTHING_RATE == 3000.0
    assert pico.smoother.max_delta_per_second == PICO_COMMAND_SMOOTHING_RATE
    assert pico.backend.position_kp == 10.0
    assert pico.backend.joint_damping == 0.8


@pytest.mark.parametrize("mode", ["manual", "glove", "ros2"])
def test_non_camera_live_modes_keep_the_stable_smoothing_rate(mode: str) -> None:
    runtime = OfficialRuntime(
        RuntimeConfig(hand="right", input=mode),
        camera_target=lambda *_args: None,
    )

    assert runtime.smoother.max_delta_per_second == DEFAULT_COMMAND_SMOOTHING_RATE


def test_replay_keeps_the_stable_smoothing_rate() -> None:
    path = Path(__file__).parents[2] / "data" / "glove_sample.jsonl"
    runtime = OfficialRuntime(
        RuntimeConfig(hand="right", input="replay", replay_path=path),
        camera_target=lambda *_args: None,
    )

    assert runtime.smoother.max_delta_per_second == DEFAULT_COMMAND_SMOOTHING_RATE


@pytest.mark.parametrize(
    "events",
    [
        (SafetyEvent.HOLD,),
        (SafetyEvent.DISARM,),
        (SafetyEvent.ESTOP,),
        (SafetyEvent.ESTOP, SafetyEvent.RESET_ESTOP),
    ],
)
def test_explicit_safety_event_cancels_pending_camera_auto_arm(events) -> None:
    runtime = OfficialRuntime(
        RuntimeConfig(hand="right", input="camera", camera_auto_arm=True),
        camera_target=lambda *_args: None,
    )
    runtime.queues = RuntimeQueues(Queue(maxsize=1), Queue(), Queue(maxsize=1), Queue(maxsize=1))
    runtime.camera_queue = Queue(maxsize=1)
    for event in events:
        runtime.queues.events.put(event)
    runtime._drain_events(now=0.01)

    diagnostics = CameraDiagnostics("camera:0", "TRACKING", True, 30, 30, 30, 4, "right", 0.9)
    wanted = OfficialCommand20.from_values([20] * 20)
    runtime.camera_queue.put(
        CameraWorkerUpdate(SourceFrame(0.02, 3, "camera", "right", wanted), None, diagnostics)
    )

    runtime._poll_camera(now=0.02)

    decision = runtime.arbiter.tick(0.02)
    assert not decision.armed
    assert decision.hold
    assert decision.command != wanted


def test_runtime_ignores_arm_while_estop_is_latched() -> None:
    runtime = OfficialRuntime(RuntimeConfig(hand="right", input="manual"))
    runtime._handle_safety_event(SafetyEvent.ESTOP, now=0.0)

    runtime._handle_safety_event(SafetyEvent.ARM, now=0.01)

    decision = runtime.arbiter.tick(0.01)
    assert decision.estopped
    assert not decision.armed


def test_camera_display_uses_dedicated_dashboard_queue() -> None:
    runtime = OfficialRuntime(
        RuntimeConfig(hand="right", input="camera"),
        camera_target=lambda *_args: None,
    )
    runtime.camera_queue = Queue(maxsize=1)
    diagnostics = CameraDiagnostics("camera:0", "TRACKING", True, 30, 30, 30, 4, "right", 0.9)
    display = CameraDisplayFrame(
        0.02,
        np.zeros((24, 32, 3), dtype="uint8"),
        np.zeros((21, 2)),
        diagnostics,
    )
    runtime.camera_queue.put(CameraWorkerUpdate(None, display, diagnostics))
    runtime._poll_camera(now=0.02)
    assert runtime.queues.camera.get(timeout=0.5) is not None


def test_camera_runtime_counts_landmark_and_command_frames() -> None:
    runtime = OfficialRuntime(
        RuntimeConfig(hand="right", input="camera"),
        camera_target=lambda *_args: None,
    )
    runtime.camera_queue = Queue(maxsize=1)
    diagnostics = CameraDiagnostics("camera:0", "TRACKING", True, 30, 30, 30, 4, "right", 0.9)
    display = CameraDisplayFrame(
        0.02, np.zeros((24, 32, 3), dtype="uint8"), np.zeros((21, 2)), diagnostics
    )
    wanted = OfficialCommand20.from_values([20] * 20)
    runtime.camera_queue.put(
        CameraWorkerUpdate(SourceFrame(0.02, 3, "camera", "right", wanted), display, diagnostics)
    )
    runtime._poll_camera(now=0.02)
    assert runtime.camera_landmark_frames == 1
    assert runtime.camera_command_frames == 1


def test_camera_fatal_update_disarms_and_holds() -> None:
    runtime = OfficialRuntime(
        RuntimeConfig(hand="right", input="camera", camera_auto_arm=True),
        camera_target=lambda *_args: None,
    )
    runtime.camera_queue = Queue(maxsize=1)
    diagnostics = CameraDiagnostics("camera:0", "FATAL", False, 0, 0, 0, 0, None, 0, "pin exited")
    runtime.camera_queue.put(CameraWorkerUpdate(None, None, diagnostics, "pin exited"))
    runtime._poll_camera(now=0.02)
    assert runtime.camera_updates == 1
    decision = runtime.arbiter.tick(0.02)
    assert decision.hold and not decision.armed
