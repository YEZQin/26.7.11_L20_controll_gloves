"""Command-line interface for validation, data generation and simulation."""

from __future__ import annotations

import argparse
from datetime import datetime
from pathlib import Path
import sys
from typing import Sequence

from .app import SimulationApp
from .backend import HandBackend, PyBulletBackend
from .mapping import L20Mapper
from .mjcf import validate_l20_mjcf
from .model import validate_l20_model
from .mujoco_backend import MujocoBackend
from .paths import data_root, mjcf_path, urdf_path
from .recorder import FrameRecorder
from .sources import CsvSource, PresetSource, StaticSource, write_csv
from .trajectory import generate_trajectory
from .trajectory_view import TrajectoryMonitor


def _positive_int(value: str) -> int:
    number = int(value)
    if number < 1:
        raise argparse.ArgumentTypeError("must be a positive integer")
    return number


def _parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        prog="l20-sim", description="LinkerHand L20 simulation platform"
    )
    subparsers = parser.add_subparsers(dest="command", required=True)

    validate = subparsers.add_parser(
        "validate", help="validate official URDF, MJCF and meshes"
    )
    validate.add_argument("--hand", choices=("left", "right", "both"), default="both")

    generate = subparsers.add_parser(
        "generate-sample", help="generate the official open/fist CSV"
    )
    generate.add_argument("--output", type=Path, default=data_root() / "sample_open_fist.csv")

    subparsers.add_parser("list-presets", help="list official L20 gestures")

    for name, gui, help_text in (
        ("smoke", False, "run a finite headless simulation check"),
        ("run", True, "open the interactive MuJoCo visualizer"),
    ):
        command = subparsers.add_parser(name, help=help_text)
        command.set_defaults(gui=gui, trajectory_window=gui)
        command.add_argument(
            "--backend", choices=("mujoco", "pybullet"), default="mujoco"
        )
        command.add_argument("--hand", choices=("left", "right"), default="right")
        command.add_argument("--preset", default="张开")
        command.add_argument("--csv", type=Path)
        command.add_argument(
            "--frames", type=int if gui else _positive_int, default=0 if gui else 120
        )
        command.add_argument("--loop", action="store_true")
        command.add_argument("--speed", type=float, default=1.0)
        command.add_argument("--log", type=Path)
        if gui:
            command.add_argument(
                "--no-trajectory-window",
                action="store_false",
                dest="trajectory_window",
                help="do not open the synchronized raw trajectory window",
            )
    return parser


def _validate(hand: str) -> int:
    hands = ("left", "right") if hand == "both" else (hand,)
    for selected in hands:
        model = validate_l20_model(urdf_path(selected))
        mjcf = validate_l20_mjcf(mjcf_path(selected), model)
        print(
            f"{selected}: OK - {len(model.joints)} joints, {len(model.revolute)} revolute, "
            f"{len(model.mimics)} mimic, {len(model.independent_revolute)} independent, "
            f"{len(model.mesh_paths)} meshes, {len(mjcf.actuator_joints)} MuJoCo actuators"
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


def _make_backend(name: str, hand: str, gui: bool) -> HandBackend:
    if name == "mujoco":
        return MujocoBackend(hand, gui=gui)
    if name == "pybullet":
        return PyBulletBackend(hand, gui=gui)
    raise ValueError(f"unknown backend: {name}")


def _simulate(args: argparse.Namespace) -> int:
    model = validate_l20_model(urdf_path(args.hand))
    validate_l20_mjcf(mjcf_path(args.hand), model)
    mapper = L20Mapper.for_hand(args.hand, model)
    presets = PresetSource()
    if args.csv is not None:
        source = CsvSource(args.csv)
        plot_samples = source.samples
    else:
        source = StaticSource(presets.motion_sample(args.preset))
        plot_samples = (source.motion_sample,)

    log_path = args.log
    if args.gui and log_path is None:
        stamp = datetime.now().strftime("%Y%m%d-%H%M%S")
        log_path = data_root() / "logs" / f"l20-{args.hand}-{stamp}.jsonl"
    recorder = FrameRecorder(log_path) if log_path is not None else None
    backend = _make_backend(args.backend, args.hand, args.gui)
    monitor = TrajectoryMonitor(plot_samples) if args.trajectory_window else None
    if monitor is not None:
        monitor.start()
    app = SimulationApp(
        mapper,
        source,
        backend,
        safe_command=presets.get("张开"),
        recorder=recorder,
        frame_sink=None if monitor is None else monitor.publish,
        loop=args.loop,
        speed=args.speed,
        real_time=args.gui,
    )
    if args.gui:
        print("Controls: SPACE pause | . single step | L loop | +/- speed | E stop | Q quit")
    try:
        result = app.run(max_frames=None if args.frames == 0 else args.frames)
    finally:
        if monitor is not None:
            monitor.close()
    backend_label = "MuJoCo" if args.backend == "mujoco" else "PyBullet"
    mode = f"{backend_label} GUI" if args.gui else f"{backend_label} DIRECT smoke"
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
