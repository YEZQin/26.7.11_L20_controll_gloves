"""Linux-side JSONL service for dex-retargeting against official L20 URDFs."""

from __future__ import annotations

import argparse
from dataclasses import dataclass
import json
import math
from pathlib import Path
import sys
import time
from typing import Any, Mapping, Sequence
import xml.etree.ElementTree as ET

import numpy as np

from .protocol import SDK_L20_MAXIMUMS, SDK_L20_MINIMUMS, SDK_URDF_JOINT_TO_SLOT
from .retarget_geometry import (
    RobotVectorGeometry,
    aligned_vector_reference,
    measure_robot_geometry,
)


class ProtocolError(ValueError):
    """A request or optimizer response cannot safely drive the hand."""


@dataclass(slots=True)
class RetargetingService:
    hand: str
    retargeting: Any
    target_joint_names: tuple[str, ...]
    geometry: RobotVectorGeometry


def _config_path(hand: str, project_root: Path) -> Path:
    if hand not in {"left", "right"}:
        raise ValueError("hand must be left or right")
    return project_root / "config" / f"dex_l20_{hand}.yaml"


def load_vector_config(hand: str, project_root: Path) -> dict[str, Any]:
    root = Path(project_root).resolve()
    path = _config_path(hand, root)
    raw = json.loads(path.read_text(encoding="utf-8"))
    config = raw.get("retargeting")
    if not isinstance(config, dict) or config.get("type") != "vector":
        raise ValueError(f"{path} must contain a vector retargeting configuration")
    expected = tuple(SDK_URDF_JOINT_TO_SLOT)
    if tuple(config.get("target_joint_names", ())) != expected:
        raise ValueError("retarget config must target the exact official q16 order")
    indices = np.asarray(config.get("target_link_human_indices"))
    if indices.shape != (2, 10) or indices.min() < 0 or indices.max() > 20:
        raise ValueError("retarget config human indices must be 2x10 within 0..20")
    origin = config.get("target_origin_link_names", ())
    task = config.get("target_task_link_names", ())
    if len(origin) != 10 or len(task) != 10:
        raise ValueError("retarget config requires ten origin/task link pairs")
    urdf = root / str(config.get("urdf_path", ""))
    if not urdf.is_file():
        raise ValueError(f"official L20 URDF is missing: {urdf}")
    xml = ET.parse(urdf).getroot()
    links = {element.attrib["name"] for element in xml.findall("link")}
    if not set(origin).union(task) <= links:
        raise ValueError("retarget config references links absent from official L20 URDF")
    revolute = {
        element.attrib["name"]
        for element in xml.findall("joint")
        if element.attrib.get("type") == "revolute" and element.find("mimic") is None
    }
    if set(expected) != revolute:
        raise ValueError("official L20 URDF independent joints differ from q16")
    return config


def parse_request(
    message: Mapping[str, Any], *, expected_hand: str
) -> tuple[int, float, str, np.ndarray]:
    if message.get("type") != "retarget":
        raise ProtocolError("request type must be retarget")
    sequence = message.get("sequence")
    timestamp = message.get("timestamp")
    hand = message.get("hand")
    if isinstance(sequence, bool) or not isinstance(sequence, int) or sequence < 0:
        raise ProtocolError("sequence must be a non-negative integer")
    if isinstance(timestamp, bool) or not isinstance(timestamp, (int, float)) or not math.isfinite(timestamp):
        raise ProtocolError("timestamp must be finite")
    if hand != expected_hand:
        raise ProtocolError(f"request hand must be {expected_hand}")
    try:
        landmarks = np.asarray(message.get("landmarks"), dtype=np.float32)
    except (TypeError, ValueError) as exc:
        raise ProtocolError("landmarks must be finite 21x3") from exc
    if landmarks.shape != (21, 3) or not np.isfinite(landmarks).all():
        raise ProtocolError("landmarks must be finite 21x3")
    return sequence, float(timestamp), str(hand), landmarks


def retarget_once(service: RetargetingService, request: Mapping[str, Any]) -> dict[str, Any]:
    sequence, timestamp, hand, landmarks = parse_request(request, expected_hand=service.hand)
    indices = np.asarray(service.retargeting.optimizer.target_link_human_indices, dtype=int)
    try:
        reference = aligned_vector_reference(
            landmarks, indices, service.geometry, hand
        )
    except ValueError as exc:
        raise ProtocolError(str(exc)) from exc
    started = time.perf_counter()
    qpos = np.asarray(service.retargeting.retarget(reference), dtype=float)
    names = tuple(service.retargeting.joint_names)
    try:
        raw = {
            name: float(qpos[names.index(name)])
            for name in service.target_joint_names
        }
    except (IndexError, ValueError) as exc:
        raise ProtocolError("optimizer output does not cover exact q16") from exc
    if tuple(raw) != tuple(SDK_URDF_JOINT_TO_SLOT) or not np.isfinite(tuple(raw.values())).all():
        raise ProtocolError("optimizer output must contain finite exact q16")
    named = {
        name: min(
            SDK_L20_MAXIMUMS[hand][SDK_URDF_JOINT_TO_SLOT[name]],
            max(SDK_L20_MINIMUMS[hand][SDK_URDF_JOINT_TO_SLOT[name]], value),
        )
        for name, value in raw.items()
    }
    return {
        "type": "result",
        "sequence": sequence,
        "timestamp": timestamp,
        "hand": hand,
        "q16": named,
        "latency_ms": (time.perf_counter() - started) * 1000.0,
    }


def build_service(hand: str, project_root: Path) -> RetargetingService:
    config = load_vector_config(hand, project_root)
    try:
        from dex_retargeting.retargeting_config import RetargetingConfig
    except ImportError as exc:
        raise RuntimeError("dex_retargeting is not installed in the WSL camera environment") from exc
    RetargetingConfig.set_default_urdf_dir(Path(project_root).resolve())
    loaded = RetargetingConfig.load_from_file(_config_path(hand, Path(project_root)))
    engine = loaded.build()
    engine.optimizer.set_joint_limit(engine.joint_limits, epsilon=0.0)
    geometry = measure_robot_geometry(
        engine,
        config["target_origin_link_names"],
        config["target_task_link_names"],
        hand,
    )
    return RetargetingService(
        hand, engine, tuple(config["target_joint_names"]), geometry
    )


def _write(message: Mapping[str, Any], stream: Any = sys.stdout) -> None:
    stream.write(json.dumps(message, separators=(",", ":"), allow_nan=False) + "\n")
    stream.flush()


def serve(service: RetargetingService, input_stream: Any = sys.stdin, output_stream: Any = sys.stdout) -> int:
    _write({"type": "ready", "hand": service.hand}, output_stream)
    last_sequence = -1
    for line in input_stream:
        if not line.strip():
            continue
        try:
            request = json.loads(line)
            response = retarget_once(service, request)
            if response["sequence"] <= last_sequence:
                raise ProtocolError("request sequence is stale")
            last_sequence = int(response["sequence"])
            _write(response, output_stream)
        except (ProtocolError, json.JSONDecodeError, TypeError, ValueError) as exc:
            _write({"type": "error", "error": str(exc)}, output_stream)
    return 0


def parser() -> argparse.ArgumentParser:
    root = argparse.ArgumentParser(prog="l20-wsl-retarget")
    root.add_argument("--hand", choices=("left", "right", "both"), default="right")
    root.add_argument("--project-root", type=Path, default=Path(__file__).resolve().parents[2])
    root.add_argument("--validate", action="store_true")
    return root


def main(argv: Sequence[str] | None = None) -> int:
    args = parser().parse_args(argv)
    hands = ("left", "right") if args.hand == "both" else (args.hand,)
    try:
        services = [build_service(hand, args.project_root) for hand in hands]
        if args.validate:
            for service in services:
                print(f"{service.hand}: dex-retargeting ready q16=16")
            return 0
        if len(services) != 1:
            raise ValueError("stream service requires exactly one hand")
        return serve(services[0])
    except (OSError, RuntimeError, ValueError) as exc:
        print(f"error: {exc}", file=sys.stderr)
        return 1


if __name__ == "__main__":
    raise SystemExit(main())

