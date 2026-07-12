from __future__ import annotations

from l20_official.runtime import OfficialRuntime, RuntimeConfig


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
