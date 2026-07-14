from __future__ import annotations

import io
import json
from pathlib import Path
import time
import inspect

import numpy as np

from l20_official.camera_frames import HandLandmarkFrame
from l20_official.dex_service import DexRetargetClient, build_wsl_command, windows_to_wsl_path
from l20_official.protocol import SDK_URDF_JOINT_TO_SLOT


class FakeProcess:
    def __init__(self, stdout: str) -> None:
        self.stdout = io.StringIO(stdout)
        self.stderr = io.StringIO("diagnostic\n")
        self.stdin = io.StringIO()
        self.returncode = None
        self.terminated = False

    def poll(self):
        return self.returncode

    def wait(self, timeout=None):
        self.returncode = 0
        return 0

    def terminate(self):
        self.terminated = True
        self.returncode = -15

    def kill(self):
        self.returncode = -9


def q16() -> dict[str, float]:
    return {name: index / 100.0 for index, name in enumerate(SDK_URDF_JOINT_TO_SLOT)}


def hand_frame(sequence: int = 3) -> HandLandmarkFrame:
    return HandLandmarkFrame(
        1.0,
        sequence,
        "right",
        0.9,
        np.zeros((8, 8, 3), np.uint8),
        np.zeros((21, 2)),
        np.zeros((21, 3)),
    )


def output_lines(*messages: dict) -> str:
    return "".join(json.dumps(item) + "\n" for item in messages)


def test_windows_path_and_wsl_command_are_argument_safe() -> None:
    assert windows_to_wsl_path(Path(r"D:\yezq\L20 project")) == "/mnt/d/yezq/L20 project"
    command = build_wsl_command("right", Path(r"D:\yezq\L20 project"))
    assert command[:5] == ["wsl.exe", "-d", "Ubuntu-22.04", "--cd", "/mnt/d/yezq/L20 project"]
    assert command[-2:] == ["--hand", "right"]


def test_client_accepts_ready_and_matching_named_result() -> None:
    process = FakeProcess(
        output_lines(
            {"type": "ready", "hand": "right"},
            {"type": "result", "sequence": 3, "timestamp": 1.0, "hand": "right", "q16": q16(), "latency_ms": 4.0},
        )
    )
    client = DexRetargetClient("right", popen=lambda *args, **kwargs: process)
    client.start(timeout=0.5)
    client.request(hand_frame())
    deadline = time.monotonic() + 0.5
    result = None
    while result is None and time.monotonic() < deadline:
        result = client.poll_latest(now=1.01)
        time.sleep(0.001)
    assert result is not None and result.sequence == 3
    assert tuple(result.q16) == tuple(SDK_URDF_JOINT_TO_SLOT)
    sent = json.loads(process.stdin.getvalue().strip())
    assert np.asarray(sent["landmarks"]).shape == (21, 3)
    client.close()


def test_client_rejects_malformed_result_without_returning_command() -> None:
    process = FakeProcess(
        output_lines(
            {"type": "ready", "hand": "right"},
            {"type": "result", "sequence": 3, "timestamp": 1.0, "hand": "right", "q16": {}},
        )
    )
    client = DexRetargetClient("right", popen=lambda *args, **kwargs: process)
    client.start(timeout=0.5)
    time.sleep(0.02)
    assert client.poll_latest(now=1.01) is None
    assert "exact q16" in client.last_error
    client.close()


def test_client_accepts_freshly_received_result_from_older_camera_frame() -> None:
    process = FakeProcess(
        output_lines(
            {"type": "ready", "hand": "right"},
            {"type": "result", "sequence": 3, "timestamp": 1.0, "hand": "right", "q16": q16()},
        )
    )
    client = DexRetargetClient("right", timeout_seconds=0.150, popen=lambda *args, **kwargs: process)
    client.start(timeout=0.5)
    deadline = time.monotonic() + 0.5
    result = None
    while result is None and time.monotonic() < deadline:
        result = client.poll_latest(now=10.0)
        time.sleep(0.001)
    assert result is not None
    assert result.sequence == 3
    client.close()


def test_client_replaces_non_utf8_wsl_diagnostics() -> None:
    process = FakeProcess(output_lines({"type": "ready", "hand": "right"}))
    captured = {}

    def launch(*args, **kwargs):
        captured.update(kwargs)
        return process

    client = DexRetargetClient("right", popen=launch)
    client.start(timeout=0.5)
    assert captured["errors"] == "replace"
    client.close()


def test_default_start_timeout_covers_cold_pinocchio_build() -> None:
    timeout = inspect.signature(DexRetargetClient.start).parameters["timeout"].default
    assert timeout >= 60.0
