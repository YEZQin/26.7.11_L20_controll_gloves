"""Vendor-neutral data-glove UDP, calibration and deterministic replay input."""

from __future__ import annotations

from dataclasses import dataclass
import json
import math
from pathlib import Path
import socket
from typing import Any, Iterator, Mapping

from .protocol import OfficialCommand20


def _finite(value: object, name: str) -> float:
    if isinstance(value, bool):
        raise ValueError(f"{name} must be finite")
    try:
        result = float(value)
    except (TypeError, ValueError) as exc:
        raise ValueError(f"{name} must be finite") from exc
    if not math.isfinite(result):
        raise ValueError(f"{name} must be finite")
    return result


@dataclass(frozen=True, slots=True)
class PalmPose:
    position: tuple[float, float, float]
    quaternion: tuple[float, float, float, float]


@dataclass(frozen=True, slots=True)
class GloveFrame:
    timestamp: float
    sequence: int
    hand: str
    mode: str
    raw_joints: tuple[float, ...]
    joint_names: tuple[str, ...]
    palm_pose: PalmPose | None


@dataclass(frozen=True, slots=True)
class JointCalibration:
    open: float
    closed: float
    slot: int


@dataclass(frozen=True, slots=True)
class GloveCalibration:
    joints: Mapping[str, JointCalibration]

    @classmethod
    def from_dict(cls, value: Mapping[str, Mapping[str, object]]) -> "GloveCalibration":
        joints: dict[str, JointCalibration] = {}
        for name, raw in value.items():
            opened = _finite(raw.get("open"), f"{name}.open")
            closed = _finite(raw.get("closed"), f"{name}.closed")
            if math.isclose(opened, closed):
                raise ValueError(f"calibration span for {name} must be non-zero")
            slot = int(raw.get("slot", -1))
            if slot < 0 or slot >= 20 or 11 <= slot <= 14:
                raise ValueError(f"calibration slot for {name} must be an active L20 slot")
            joints[str(name)] = JointCalibration(opened, closed, slot)
        return cls(joints)


def _parse_palm_pose(value: object) -> PalmPose | None:
    if value is None:
        return None
    if not isinstance(value, list) or len(value) != 7:
        raise ValueError("palm_pose must contain xyz and xyzw quaternion")
    numbers = tuple(_finite(item, "palm_pose") for item in value)
    quaternion = numbers[3:]
    norm = math.sqrt(sum(item * item for item in quaternion))
    if norm <= 1e-12:
        raise ValueError("palm_pose quaternion must be non-zero")
    return PalmPose(numbers[:3], tuple(item / norm for item in quaternion))


def decode_glove_datagram(payload: bytes) -> GloveFrame:
    try:
        data = json.loads(payload.decode("utf-8"))
    except (UnicodeDecodeError, json.JSONDecodeError) as exc:
        raise ValueError(f"invalid glove JSON: {exc}") from exc
    if not isinstance(data, dict):
        raise ValueError("glove frame must be a JSON object")
    timestamp = _finite(data.get("timestamp"), "timestamp")
    sequence = data.get("sequence")
    if isinstance(sequence, bool) or not isinstance(sequence, int) or sequence < 0:
        raise ValueError("sequence must be a non-negative integer")
    hand = data.get("hand")
    if hand not in {"left", "right"}:
        raise ValueError("hand must be left or right")
    mode = data.get("mode")
    if mode not in {"command20", "named_joints"}:
        raise ValueError("mode must be command20 or named_joints")
    raw = data.get("joints")
    if not isinstance(raw, list):
        raise ValueError("joints must be an array")
    joints = tuple(_finite(value, "joints") for value in raw)
    names_value = data.get("joint_names", [])
    if not isinstance(names_value, list) or not all(isinstance(name, str) and name for name in names_value):
        raise ValueError("joint_names must be an array of non-empty strings")
    names = tuple(names_value)
    if mode == "command20" and len(joints) != 20:
        raise ValueError("command20 glove frame requires 20 joints")
    if mode == "named_joints" and len(names) != len(joints):
        raise ValueError("named_joints frame requires matching joint_names")
    return GloveFrame(timestamp, sequence, hand, mode, joints, names, _parse_palm_pose(data.get("palm_pose")))


class GloveRetargeter:
    def __init__(self, calibration: GloveCalibration | None = None) -> None:
        self.calibration = calibration

    def map(self, frame: GloveFrame) -> OfficialCommand20:
        if frame.mode == "command20":
            return OfficialCommand20.from_values(frame.raw_joints)
        if self.calibration is None:
            raise ValueError("named_joints input requires calibration")
        values = [255.0] * 20
        for name, value in zip(frame.joint_names, frame.raw_joints):
            if name not in self.calibration.joints:
                raise ValueError(f"calibration is missing named joint {name}")
            spec = self.calibration.joints[name]
            ratio = (value - spec.open) / (spec.closed - spec.open)
            values[spec.slot] = min(1.0, max(0.0, ratio)) * 255.0
        return OfficialCommand20.from_values(values)


class UdpGloveReceiver:
    def __init__(self, host: str = "127.0.0.1", port: int = 15020) -> None:
        self.socket = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.socket.bind((host, port))

    @property
    def address(self) -> tuple[str, int]:
        host, port = self.socket.getsockname()[:2]
        return str(host), int(port)

    def receive_once(self, *, timeout: float | None = None) -> GloveFrame:
        self.socket.settimeout(timeout)
        payload, _ = self.socket.recvfrom(65535)
        return decode_glove_datagram(payload)

    def close(self) -> None:
        self.socket.close()

    def __enter__(self) -> "UdpGloveReceiver":
        return self

    def __exit__(self, *_: object) -> None:
        self.close()


class GloveReplay:
    def __init__(self, path: Path) -> None:
        self.path = Path(path)

    def __iter__(self) -> Iterator[GloveFrame]:
        with self.path.open("rb") as stream:
            for line_number, line in enumerate(stream, 1):
                if not line.strip():
                    continue
                try:
                    yield decode_glove_datagram(line)
                except ValueError as exc:
                    raise ValueError(f"invalid glove replay line {line_number}: {exc}") from exc

