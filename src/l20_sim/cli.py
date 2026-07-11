"""Command-line interface for validation, sample generation and simulation."""

from __future__ import annotations

import argparse
from datetime import datetime
from pathlib import Path
import sys
from typing import Sequence

from .app import SimulationApp
from .backend import PyBulletBackend
from .mapping import L20Mapper
from .model import validate_l20_model
from .paths import data_root, urdf_path
from .recorder import FrameRecorder
from .sources import CsvSource, PresetSource, StaticSource, write_csv
from .trajectory import generate_trajectory


def _positive_int(value: str) -> int:
    number = int(value)
    if number < 1:
        raise argparse.ArgumentTypeError("must be a positive integer")
    return number


def _parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(prog="l20-sim", description="LinkerHand L20 simulation platform")
    subparsers = parser.add_subparsers(dest="command", required=True)

    validate = subparsers.add_parser("validate", help="validate official URDF and meshes")
    validate.add_argument("--hand", choices=("left", "right", "both"), default="both")

    generate = subparsers.add_parser("generate-sample", help="generate the official open/fist CSV")
    generate.add_argument("--output", type=Path, default=data_root() / "sample_open_fist.csv")

    subparsers.add_parser("list-presets", help="list official L20 gestures")

    for name, gui, help_text in (
        ("smoke", False, "run a finite DIRECT-mode simulation check"),
        ("run", True, "open the interactive PyBullet visualizer"),
    ):
        command = subparsers.add_parser(name, help=help_text)
        command.set_defaults(gui=gui)
        command.add_argument("--hand", choices=("left", "right"), default="right")
        command.add_argument("--preset", default="张开")
        command.add_argument("--csv", type=Path)
        command.add_argument("--frames", type=int if gui else _positive_int, default=120 if not gui else 0)
        command.add_argument("--loop", action="store_true")
        command.add_argument("--speed", type=float, default=1.0)
        command.add_argument("--log", type=Path)
    return parser


def _validate(hand: str) -> int:
    hands = ("left", "right") if hand == "both" else (hand,)
    for selected in hands:
        model = validate_l20_model(urdf_path(selected))
        print(
            f"{selected}: OK - {len(model.joints)} joints, {len(model.revolute)} revolute, "
            f"{len(model.mimics)} mimic, {len(model.independent_revolute)} independent, "
            f"{len(model.mesh_paths)} meshes"
        )
    return 0


def _generate(output: Path) -> int:
    presets = PresetSource()
    poses = [(name, presets.get(name)) for name in ("张开", "握拳", "张开")]
    samples = generate_trajectory(
        poses, transition_seconds=2.0, hz=100, source="official-sdk-sample"
    )
    write_csv(output, samples)
    print(f"wrote {len(samples)} samples ({samples[-1].timestamp:.1f}s) to {output}")
    return 0


def _simulate(args: argparse.Namespace) -> int:
    model = validate_l20_model(urdf_path(args.hand))
    mapper = L20Mapper.for_hand(args.hand, model)
    presets = PresetSource()
    if args.csv is not None:
        source = CsvSource(args.csv)
    else:
        source = StaticSource(presets.motion_sample(args.preset))
    log_path = args.log
    if args.gui and log_path is None:
        stamp = datetime.now().strftime("%Y%m%d-%H%M%S")
        log_path = data_root() / "logs" / f"l20-{args.hand}-{stamp}.jsonl"
    recorder = FrameRecorder(log_path) if log_path is not None else None
    backend = PyBulletBackend(args.hand, gui=args.gui)
    app = SimulationApp(
        mapper, source, backend, safe_command=presets.get("张开"), recorder=recorder, loop=args.loop,
        speed=args.speed, real_time=args.gui,
    )
    if args.gui:
        print("Controls: SPACE pause | . single step | L loop | +/- speed | E stop | Q quit")
    result = app.run(max_frames=None if args.frames == 0 else args.frames)
    mode = "GUI" if args.gui else "DIRECT smoke"
    print(
        f"{mode} OK: hand={args.hand}, frames={result.frames}, "
        f"simulation_time={result.simulation_time:.4f}s"
    )
    if log_path is not None:
        print(f"log: {log_path}")
    return 0


def main(argv: Sequence[str] | None = None) -> int:
    parser = _parser()
    args = parser.parse_args(argv)
    try:
        if args.command == "validate":
            return _validate(args.hand)
        if args.command == "generate-sample":
            return _generate(args.output)
        if args.command == "list-presets":
            print("\n".join(PresetSource().names))
            return 0
        if args.command in {"smoke", "run"}:
            return _simulate(args)
        parser.error(f"unknown command {args.command}")
    except (OSError, ValueError, KeyError, RuntimeError) as exc:
        print(f"error: {exc}", file=sys.stderr)
        return 1
    return 1
