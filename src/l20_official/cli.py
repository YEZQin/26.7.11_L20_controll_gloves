"""Command-line interface for the official L20 teleoperation platform."""

from __future__ import annotations

import argparse
from pathlib import Path
import socket
import sys
from typing import Sequence

from .glove import GloveReplay, UdpGloveReceiver
from .manifest import OfficialManifest
from .runtime import OfficialRuntime, RuntimeConfig
from .tactile import TactileReplay


def _non_negative(value: str) -> int:
    number = int(value)
    if number < 0:
        raise argparse.ArgumentTypeError("value must be non-negative")
    return number


def parser() -> argparse.ArgumentParser:
    root = argparse.ArgumentParser(prog="l20-official", description="官方 L20 MuJoCo 遥操与传感控制站")
    commands = root.add_subparsers(dest="command", required=True)
    validate = commands.add_parser("validate", help="校验官方 URDF/MJCF、哈希和关节映射")
    validate.add_argument("--hand", choices=("left", "right", "both"), default="both")

    gui = commands.add_parser("gui", help="打开 MuJoCo 模型窗口与四页控制站")
    gui.add_argument("--hand", choices=("left", "right"), default="right")
    gui.add_argument("--input", choices=("manual", "glove", "replay", "ros2"), default="manual")
    gui.add_argument("--replay-path", type=Path)
    gui.add_argument("--tactile", choices=("simulated", "replay", "ros2"), default="simulated")
    gui.add_argument("--tactile-replay-path", type=Path)
    gui.add_argument("--frames", type=_non_negative, default=0)
    gui.add_argument("--glove-host", default="127.0.0.1")
    gui.add_argument("--glove-port", type=int, default=15020)
    gui.add_argument("--viewer", action=argparse.BooleanOptionalAction, default=True)
    gui.add_argument("--dashboard", action=argparse.BooleanOptionalAction, default=True)
    gui.add_argument("--real-time", action=argparse.BooleanOptionalAction, default=True)

    listen = commands.add_parser("glove-listen", help="仅校验并显示 UDP 数据手套帧")
    listen.add_argument("--host", default="127.0.0.1")
    listen.add_argument("--port", type=int, default=15020)
    listen.add_argument("--count", type=_non_negative, default=0)
    listen.add_argument("--timeout", type=float, default=None)

    replay = commands.add_parser("glove-replay", help="把 JSONL 原始手部数据驱动到官方 L20 MuJoCo")
    replay.add_argument("path", type=Path)
    replay.add_argument("--hand", choices=("left", "right"), default="right")
    replay.add_argument("--frames", type=_non_negative, default=2500)
    replay.add_argument("--gui", action="store_true")

    tactile = commands.add_parser("tactile-replay", help="校验并回放五指 12x6 触觉样例")
    tactile.add_argument("path", type=Path)
    return root


def _validate(hand: str) -> int:
    manifest = OfficialManifest.load()
    hands = ("left", "right") if hand == "both" else (hand,)
    for selected in hands:
        report = manifest.validate(selected)
        print(
            f"{selected}: ok={str(report.ok).lower()} mapping={report.mapping_profile} "
            f"urdf_revolute={report.revolute_count} mimic={report.mimic_count} "
            f"meshes={report.mesh_count} hardware_output=false"
        )
        for conflict in report.upstream_conflicts:
            print(f"  conflict: {conflict}; selected={report.mapping_profile}")
    return 0


def _run_runtime(config: RuntimeConfig, frames: int) -> int:
    result = OfficialRuntime(config).run(max_frames=None if frames == 0 else frames)
    print(
        f"frames={result.frames} sim_time={result.simulation_time:.3f}s "
        f"backend={result.backend} mapping={result.mapping_profile} "
        f"hold={str(result.hold).lower()} hardware_output=false"
    )
    return 0


def dispatch(args: argparse.Namespace) -> int:
    if args.command == "validate":
        return _validate(args.hand)
    if args.command == "gui":
        if args.input == "replay" and args.replay_path is None:
            raise ValueError("gui --input replay requires --replay-path")
        if args.tactile == "replay" and args.tactile_replay_path is None:
            raise ValueError("gui --tactile replay requires --tactile-replay-path")
        return _run_runtime(
            RuntimeConfig(
                hand=args.hand, gui=args.dashboard, viewer=args.viewer, input=args.input,
                tactile=args.tactile, glove_host=args.glove_host, glove_port=args.glove_port,
                replay_path=args.replay_path, tactile_replay_path=args.tactile_replay_path,
                real_time=args.real_time,
            ),
            args.frames,
        )
    if args.command == "glove-replay":
        if not list(GloveReplay(args.path)):
            raise ValueError("glove replay contains no frames")
        return _run_runtime(
            RuntimeConfig(
                hand=args.hand, gui=args.gui, viewer=args.gui, input="replay",
                replay_path=args.path, tactile="simulated", real_time=args.gui,
            ),
            args.frames,
        )
    if args.command == "glove-listen":
        with UdpGloveReceiver(args.host, args.port) as receiver:
            print(f"listening udp://{receiver.address[0]}:{receiver.address[1]} hardware_output=false")
            received = 0
            while args.count == 0 or received < args.count:
                try:
                    frame = receiver.receive_once(timeout=args.timeout)
                except socket.timeout:
                    print("glove receive timeout", file=sys.stderr)
                    return 1
                print(f"seq={frame.sequence} hand={frame.hand} mode={frame.mode} joints={len(frame.raw_joints)}")
                received += 1
        return 0
    if args.command == "tactile-replay":
        frames = list(TactileReplay(args.path))
        if not frames:
            raise ValueError("tactile replay contains no frames")
        for frame in frames:
            masses = ", ".join(f"{finger}={summary.mass:.1f}" for finger, summary in frame.summary.items())
            print(f"t={frame.timestamp:.3f} {masses} palm={frame.palm_status.value}")
        return 0
    raise ValueError(f"unknown command {args.command}")


def main(argv: Sequence[str] | None = None) -> int:
    try:
        return dispatch(parser().parse_args(argv))
    except (OSError, RuntimeError, ValueError) as exc:
        print(f"error: {exc}", file=sys.stderr)
        return 1


if __name__ == "__main__":
    raise SystemExit(main())
