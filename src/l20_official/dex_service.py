"""Supervised Windows client for the WSL dex-retargeting JSONL service."""

from __future__ import annotations

from collections import deque
import json
import math
from pathlib import Path
from queue import Empty, Full, Queue
import subprocess
import threading
import time
from typing import Any, Callable, Mapping

from .camera_frames import DexRetargetResult, HandLandmarkFrame
from .protocol import SDK_URDF_JOINT_TO_SLOT


def windows_to_wsl_path(path: Path) -> str:
    text = str(path).replace("\\", "/")
    if len(text) < 3 or text[1:3] != ":/":
        raise ValueError(f"expected an absolute Windows path, got {path}")
    return f"/mnt/{text[0].lower()}/{text[3:]}"


def build_wsl_command(hand: str, project_root: Path) -> list[str]:
    if hand not in {"left", "right"}:
        raise ValueError("hand must be left or right")
    linux_root = windows_to_wsl_path(project_root)
    return [
        "wsl.exe", "-d", "Ubuntu-22.04", "--cd", linux_root,
        "env", "PYTHONPATH=src", "./.wsl-camera/bin/python", "-m", "l20_official.wsl_retarget_service",
        "--hand", hand,
    ]


def _latest_put(channel: Queue[Any], value: object) -> None:
    try:
        channel.put_nowait(value)
        return
    except Full:
        pass
    try:
        channel.get_nowait()
    except Empty:
        pass
    channel.put_nowait(value)


class DexRetargetClient:
    def __init__(
        self,
        hand: str,
        *,
        project_root: Path | None = None,
        timeout_seconds: float = 0.150,
        popen: Callable[..., Any] = subprocess.Popen,
    ) -> None:
        if hand not in {"left", "right"} or timeout_seconds <= 0:
            raise ValueError("invalid dex-retarget client configuration")
        self.hand = hand
        self.project_root = project_root or Path(__file__).resolve().parents[2]
        self.timeout_seconds = float(timeout_seconds)
        self._popen = popen
        self._process: Any | None = None
        self._ready: Queue[Mapping[str, Any]] = Queue(maxsize=1)
        self._results: Queue[Mapping[str, Any]] = Queue(maxsize=1)
        self._stderr: deque[str] = deque(maxlen=40)
        self._threads: list[threading.Thread] = []
        self._last_sequence = -1
        self._last_timestamp = -math.inf
        self.last_error = ""

    @property
    def healthy(self) -> bool:
        return self._process is not None and self._process.poll() is None and not self.last_error

    @property
    def stderr_tail(self) -> tuple[str, ...]:
        return tuple(self._stderr)

    def start(self, *, timeout: float = 60.0) -> None:
        if self._process is not None:
            raise RuntimeError("dex-retarget service already started")
        self._process = self._popen(
            build_wsl_command(self.hand, self.project_root),
            stdin=subprocess.PIPE,
            stdout=subprocess.PIPE,
            stderr=subprocess.PIPE,
            text=True,
            encoding="utf-8",
            errors="replace",
            bufsize=1,
            shell=False,
        )
        self._threads = [
            threading.Thread(target=self._read_stdout, name="l20-dex-stdout", daemon=True),
            threading.Thread(target=self._read_stderr, name="l20-dex-stderr", daemon=True),
        ]
        for thread in self._threads:
            thread.start()
        try:
            message = self._ready.get(timeout=timeout)
        except Empty as exc:
            self.close()
            raise TimeoutError("WSL dex-retargeting service did not become ready") from exc
        if message.get("hand") != self.hand:
            self.close()
            raise RuntimeError("WSL dex-retargeting ready hand mismatch")

    def _read_stdout(self) -> None:
        assert self._process is not None and self._process.stdout is not None
        for line in self._process.stdout:
            try:
                message = json.loads(line)
            except json.JSONDecodeError:
                self.last_error = "malformed JSON from optimizer"
                continue
            kind = message.get("type")
            if kind == "ready":
                _latest_put(self._ready, message)
            elif kind == "result":
                message["_received_at"] = time.monotonic()
                _latest_put(self._results, message)
            elif kind == "error":
                self.last_error = str(message.get("error", "optimizer error"))
            else:
                self.last_error = "unknown optimizer message"

    def _read_stderr(self) -> None:
        assert self._process is not None and self._process.stderr is not None
        for line in self._process.stderr:
            self._stderr.append(line.rstrip())

    def request(self, frame: HandLandmarkFrame) -> None:
        if frame.hand != self.hand:
            raise ValueError("landmark hand differs from optimizer hand")
        if self._process is None or self._process.stdin is None or self._process.poll() is not None:
            raise RuntimeError("WSL dex-retargeting service is not running")
        message = {
            "type": "retarget",
            "sequence": frame.sequence,
            "timestamp": frame.timestamp,
            "hand": frame.hand,
            "landmarks": frame.mano_landmarks.tolist(),
        }
        self._process.stdin.write(json.dumps(message, separators=(",", ":"), allow_nan=False) + "\n")
        self._process.stdin.flush()

    def poll_latest(self, *, now: float) -> DexRetargetResult | None:
        latest: Mapping[str, Any] | None = None
        while True:
            try:
                latest = self._results.get_nowait()
            except Empty:
                break
        if latest is None:
            return None
        try:
            q16 = latest.get("q16")
            if not isinstance(q16, dict) or tuple(q16) != tuple(SDK_URDF_JOINT_TO_SLOT):
                raise ValueError("optimizer result must contain exact q16")
            result = DexRetargetResult(
                float(latest["timestamp"]), int(latest["sequence"]), str(latest["hand"]),
                q16, float(latest.get("latency_ms", 0.0)),
            )
            if result.hand != self.hand:
                raise ValueError("optimizer result hand mismatch")
            if result.sequence <= self._last_sequence or result.timestamp <= self._last_timestamp:
                raise ValueError("stale optimizer result")
            received_at = float(latest.get("_received_at", time.monotonic()))
            if time.monotonic() - received_at > self.timeout_seconds:
                raise ValueError("optimizer result timed out")
        except (KeyError, TypeError, ValueError) as exc:
            self.last_error = str(exc)
            return None
        self._last_sequence, self._last_timestamp = result.sequence, result.timestamp
        self.last_error = ""
        return result

    def close(self) -> None:
        process = self._process
        if process is None:
            return
        stdin = getattr(process, "stdin", None)
        if stdin is not None and not getattr(stdin, "closed", False):
            stdin.close()
        try:
            process.wait(timeout=1.0)
        except subprocess.TimeoutExpired:
            process.terminate()
            try:
                process.wait(timeout=1.0)
            except subprocess.TimeoutExpired:
                process.kill()
                process.wait(timeout=1.0)
        for thread in self._threads:
            thread.join(timeout=0.5)
        self._process = None

    def __enter__(self) -> "DexRetargetClient":
        self.start()
        return self

    def __exit__(self, *_args: object) -> None:
        self.close()
