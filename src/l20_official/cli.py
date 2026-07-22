"""Command-line interface for the official L20 teleoperation platform."""

from __future__ import annotations

import argparse
from dataclasses import replace
from pathlib import Path
import socket
import subprocess
import sys
from typing import Sequence

from .glove import GloveReplay, UdpGloveReceiver
from .manifest import OfficialManifest
from .pico_health import PicoHealthMonitor
from .pico_receiver import PicoUdpReceiver
from .runtime import OfficialRuntime, RuntimeConfig
from .tactile import TactileReplay
from .dex_service import build_wsl_command
from .hand_landmarker import install_hand_model, verify_hand_model
from .springvr_health import SpringVrIntegrityMonitor
from .springvr_launcher import MiigloveLauncher
from .springvr_receiver import SpringVrUdpReceiver


class _OfficialArgumentParser(argparse.ArgumentParser):
    def parse_known_args(
        self,
        args: Sequence[str] | None = None,
        namespace: argparse.Namespace | None = None,
    ) -> tuple[argparse.Namespace, list[str]]:
        self._selected_command = None
        parsed, remaining = super().parse_known_args(args, namespace)
        self._selected_command = getattr(parsed, "command", None)
        return parsed, remaining

    def error(self, message: str) -> None:
        if (
            self.prog.endswith(" pico-listen")
            or self._selected_command == "pico-listen"
        ):
            message = f"{message} hardware_output=false"
        super().error(message)


def _non_negative(value: str) -> int:
    number = int(value)
    if number < 0:
        raise argparse.ArgumentTypeError("value must be non-negative")
    return number


def _positive(value: str) -> int:
    number = int(value)
    if number < 1:
        raise argparse.ArgumentTypeError("value must be positive")
    return number


def _default_camera_model() -> Path:
    return Path(__file__).resolve().parents[2] / "assets" / "models" / "hand_landmarker.task"


def validate_camera_environment(hand: str, model: Path) -> None:
    try:
        import cv2
        import mediapipe
    except ImportError as exc:
        raise RuntimeError("camera dependencies are missing; install .[camera]") from exc
    if not cv2.__version__ or not mediapipe.__version__:
        raise RuntimeError("camera dependency version could not be read")
    verify_hand_model(model)
    command = build_wsl_command(hand, Path(__file__).resolve().parents[2]) + ["--validate"]
    completed = subprocess.run(
        command, text=True, encoding="utf-8", errors="replace",
        capture_output=True, timeout=60.0, check=False,
    )
    if completed.returncode:
        detail = completed.stderr.strip() or completed.stdout.strip() or "unknown WSL failure"
        raise RuntimeError(f"WSL dex-retargeting validation failed: {detail}")


def parser() -> argparse.ArgumentParser:
    root = _OfficialArgumentParser(prog="l20-official", description="官方 L20 MuJoCo 遥操与传感控制站")
    commands = root.add_subparsers(dest="command", required=True)
    validate = commands.add_parser("validate", help="校验官方 URDF/MJCF、哈希和关节映射")
    validate.add_argument("--hand", choices=("left", "right", "both"), default="both")

    gui = commands.add_parser("gui", help="打开 MuJoCo 模型窗口与六页控制站")
    gui.add_argument("--hand", choices=("left", "right"), default="right")
    gui.add_argument(
        "--input",
        choices=("manual", "glove", "replay", "camera", "ros2", "springvr", "pico"),
        default="manual",
    )
    gui.add_argument("--replay-path", type=Path)
    gui.add_argument("--tactile", choices=("simulated", "replay", "ros2"), default="simulated")
    gui.add_argument("--tactile-replay-path", type=Path)
    gui.add_argument("--frames", type=_non_negative, default=0)
    gui.add_argument("--glove-host", default="127.0.0.1")
    gui.add_argument("--glove-port", type=int, default=15020)
    gui.add_argument("--viewer", action=argparse.BooleanOptionalAction, default=True)
    gui.add_argument("--dashboard", action=argparse.BooleanOptionalAction, default=True)
    gui.add_argument("--real-time", action=argparse.BooleanOptionalAction, default=True)
    gui.add_argument("--camera", default="0")
    gui.add_argument("--camera-model", type=Path)
    gui.add_argument("--camera-width", type=_positive, default=1280)
    gui.add_argument("--camera-height", type=_positive, default=720)
    gui.add_argument("--camera-auto-arm", action=argparse.BooleanOptionalAction, default=None)
    gui.add_argument("--pico-host", default="0.0.0.0")
    gui.add_argument("--pico-port", type=int, default=15030)
    gui.add_argument(
        "--pico-auto-arm", action=argparse.BooleanOptionalAction, default=None
    )
    gui.add_argument("--springvr-sdk-root", type=Path)
    gui.add_argument("--springvr-host", default="0.0.0.0")
    gui.add_argument("--springvr-port", type=int, default=7652)
    gui.add_argument("--springvr-device-id", type=int)
    gui.add_argument("--springvr-launch", action=argparse.BooleanOptionalAction, default=None)
    gui.add_argument("--springvr-calibration-path", type=Path)
    gui.add_argument(
        "--springvr-retarget",
        choices=("direct", "calibrated"),
        default="direct",
    )

    springvr_check = commands.add_parser(
        "springvr-check", help="校验 SpringVR SDK、USB、Miiglove 与 UDP 准备状态"
    )
    springvr_check.add_argument("--sdk-root", type=Path)
    springvr_check.add_argument("--host", default="0.0.0.0")
    springvr_check.add_argument("--port", type=int, default=7652)
    springvr_check.add_argument(
        "--launch", action="store_true",
        help="显式启动已校验的 Miiglove；默认仅执行只读检查",
    )

    springvr_listen = commands.add_parser(
        "springvr-listen", help="仅监听并校验 Miiglove SpringVR UDP 二进制帧"
    )
    springvr_listen.add_argument("--host", default="0.0.0.0")
    springvr_listen.add_argument("--port", type=int, default=7652)
    springvr_listen.add_argument("--count", type=_non_negative, default=0)
    springvr_listen.add_argument("--timeout", type=float, default=None)

    pico_listen = commands.add_parser(
        "pico-listen", help="listen for and validate PICO XR Hands UDP frames"
    )
    pico_listen.add_argument("--host", default="0.0.0.0")
    pico_listen.add_argument("--port", type=int, default=15030)
    pico_listen.add_argument("--hand", choices=("left", "right"), default="right")
    pico_listen.add_argument("--count", type=_non_negative, default=0)
    pico_listen.add_argument("--timeout", type=float, default=None)

    camera_validate = commands.add_parser("camera-validate", help="校验摄像头、MediaPipe 与 WSL 优化器")
    camera_validate.add_argument("--hand", choices=("left", "right", "both"), default="both")
    camera_validate.add_argument("--model", type=Path, default=_default_camera_model())

    camera_install = commands.add_parser("camera-model-install", help="下载并校验 MediaPipe 手模型")
    camera_install.add_argument("--destination", type=Path, default=_default_camera_model())

    camera_smoke = commands.add_parser("camera-smoke", help="使用有限视频帧校验摄像头遥操链")
    camera_smoke.add_argument("--hand", choices=("left", "right"), default="right")
    camera_smoke.add_argument("--video", type=Path, required=True)
    camera_smoke.add_argument("--frames", type=_positive, default=300)
    camera_smoke.add_argument("--model", type=Path, default=_default_camera_model())
    camera_smoke.add_argument(
        "--show", action="store_true",
        help="同时显示 MuJoCo、控制站和相机骨骼窗口",
    )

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
    if args.command == "camera-model-install":
        path = install_hand_model(args.destination)
        print(f"model={path} verified=true hardware_output=false")
        return 0
    if args.command == "springvr-check":
        launcher = MiigloveLauncher(args.sdk_root)
        result = launcher.check_and_launch() if args.launch else launcher.check()
        udp_bound = False
        udp_message = ""
        receiver = None
        try:
            receiver = SpringVrUdpReceiver(args.host, args.port)
            udp_bound = True
        except OSError as exc:
            udp_message = f"SpringVR UDP bind failed: {exc}"
        finally:
            if receiver is not None:
                receiver.close()
        result = replace(
            result,
            udp_bound=udp_bound,
            message="; ".join(
                part for part in (result.message, udp_message) if part
            ),
        )
        print(
            f"sdk_ok={str(result.sdk_ok).lower()} usb_ok={str(result.usb_ok).lower()} "
            f"miiglove_running={str(result.miiglove_running).lower()} "
            f"launched={str(result.launched).lower()} "
            f"udp_bound={str(result.udp_bound).lower()} driver={result.driver!r} "
            f"sdk_fingerprint={result.sdk_fingerprint!r} message={result.message!r} "
            "hardware_output=false"
        )
        return 0 if (
            result.sdk_ok
            and result.usb_ok
            and (result.miiglove_running or result.launched)
            and result.udp_bound
        ) else 1
    if args.command == "springvr-listen":
        monitor = SpringVrIntegrityMonitor("right")
        try:
            receiver_context = SpringVrUdpReceiver(args.host, args.port)
        except OSError as exc:
            print(
                f"SpringVR UDP bind failed: {exc} hardware_output=false",
                file=sys.stderr,
            )
            return 1
        with receiver_context as receiver:
            print(
                f"listening udp://{receiver.address[0]}:{receiver.address[1]} "
                "hardware_output=false"
            )
            received = 0
            while args.count == 0 or received < args.count:
                try:
                    frame = receiver.receive_once(timeout=args.timeout)
                except (BlockingIOError, TimeoutError, socket.timeout) as exc:
                    print(
                        f"SpringVR receive timeout/unavailable: {exc} "
                        "hardware_output=false",
                        file=sys.stderr,
                    )
                    return 1
                except OSError as exc:
                    print(
                        f"SpringVR UDP receive failed: {exc} hardware_output=false",
                        file=sys.stderr,
                    )
                    return 1
                except ValueError as exc:
                    print(
                        f"SpringVR invalid frame: {exc} hardware_output=false",
                        file=sys.stderr,
                    )
                    return 1
                if frame.command != 0:
                    print(
                        f"SpringVR invalid frame: command {frame.command} is not pose data "
                        "hardware_output=false",
                        file=sys.stderr,
                    )
                    return 1
                if not monitor.accept(frame):
                    print(
                        f"SpringVR invalid frame: "
                        f"{monitor.snapshot(frame.received_at).last_error} "
                        "hardware_output=false",
                        file=sys.stderr,
                    )
                    return 1
                health = monitor.snapshot(frame.received_at)
                print(
                    f"device={frame.device_id} counter={frame.counter} fps={health.fps:.1f} "
                    f"coordinate_space={frame.coordinate_space} hardware_output=false"
                )
                received += 1
        return 0
    if args.command == "pico-listen":
        if not 0 <= args.port <= 65535:
            print(
                "PICO UDP port must be 0..65535 hardware_output=false",
                file=sys.stderr,
            )
            return 1
        monitor = PicoHealthMonitor()
        try:
            receiver_context = PicoUdpReceiver(args.host, args.port)
        except OSError as exc:
            print(
                f"PICO UDP bind failed: {exc} hardware_output=false",
                file=sys.stderr,
            )
            return 1
        with receiver_context as receiver:
            print(
                f"listening udp://{receiver.address[0]}:{receiver.address[1]} "
                f"selected_hand={args.hand} hardware_output=false"
            )
            received = 0
            while args.count == 0 or received < args.count:
                try:
                    frame = receiver.receive_once(timeout=args.timeout)
                except (BlockingIOError, TimeoutError, socket.timeout) as exc:
                    print(
                        f"PICO receive timeout/unavailable: {exc} "
                        "hardware_output=false",
                        file=sys.stderr,
                    )
                    return 1
                except OSError as exc:
                    print(
                        f"PICO UDP receive failed: {exc} hardware_output=false",
                        file=sys.stderr,
                    )
                    return 1
                except ValueError as exc:
                    print(
                        f"PICO invalid frame: {exc} hardware_output=false",
                        file=sys.stderr,
                    )
                    return 1
                if frame is None:
                    print(
                        f"discovery_or_non_pose=true pose_count={received} "
                        "hardware_output=false"
                    )
                    continue
                if frame.hand != args.hand:
                    monitor.reject(
                        f"PICO frame hand {frame.hand!r} does not match selected "
                        f"hand {args.hand!r}"
                    )
                    health = monitor.snapshot(frame.received_at)
                    print(
                        f"filtered_hand={frame.hand} selected_hand={args.hand} "
                        f"total={health.total} valid={health.valid} "
                        f"rejected={health.rejected} pose_count={received} "
                        "hardware_output=false"
                    )
                    continue
                if not frame.tracked:
                    if not monitor.tracking_lost(frame):
                        health = monitor.snapshot(frame.received_at)
                        print(
                            f"PICO invalid frame: {health.last_error} "
                            "hardware_output=false",
                            file=sys.stderr,
                        )
                        return 1
                    health = monitor.snapshot(frame.received_at)
                    print(
                        f"tracking_lost=true selected_hand={args.hand} "
                        f"seq={frame.sequence} total={health.total} "
                        f"valid={health.valid} rejected={health.rejected} "
                        f"pose_count={received} hardware_output=false"
                    )
                    continue
                if not monitor.accept(frame):
                    health = monitor.snapshot(frame.received_at)
                    print(
                        f"PICO invalid frame: {health.last_error} "
                        "hardware_output=false",
                        file=sys.stderr,
                    )
                    return 1
                received += 1
                health = monitor.snapshot(frame.received_at)
                frame_age = health.frame_age_ms or 0.0
                print(
                    f"seq={frame.sequence} hand={frame.hand} "
                    f"selected_hand={args.hand} fps={health.fps:.1f} "
                    f"frame_age_ms={frame_age:.1f} "
                    f"valid_joints={frame.joint_mask.bit_count()} "
                    f"total={health.total} valid={health.valid} "
                    f"rejected={health.rejected} dropped={health.dropped} "
                    f"out_of_order={health.out_of_order} source={frame.source!r} "
                    "hardware_output=false"
                )
        return 0
    if args.command == "camera-validate":
        hands = ("left", "right") if args.hand == "both" else (args.hand,)
        for hand in hands:
            validate_camera_environment(hand, args.model)
            print(f"{hand}: camera=true mediapipe=true wsl=true q16=16 hardware_output=false")
        return 0
    if args.command == "camera-smoke":
        if not args.video.is_file():
            raise ValueError(f"camera smoke video does not exist: {args.video}")
        result = OfficialRuntime(
            RuntimeConfig(
                hand=args.hand, input="camera", camera=str(args.video), camera_model=args.model,
                camera_auto_arm=True, viewer=args.show, gui=args.show, real_time=True,
            )
        ).run(max_frames=None, max_camera_frames=args.frames)
        moved = any(abs(value - 255.0) > 1e-6 for value in result.final_command.values)
        print(
            f"camera_frames={result.camera_frames} sim_frames={result.frames} "
            f"landmark_frames={result.camera_landmark_frames} "
            f"command_frames={result.camera_command_frames} "
            f"moved={str(moved).lower()} camera_alive={str(result.camera_alive).lower()} "
            f"backend={result.backend} hardware_output=false"
        )
        return 0 if result.camera_landmark_frames > 0 and result.camera_command_frames > 0 and moved else 1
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
                real_time=args.real_time, camera=args.camera, camera_model=args.camera_model,
                camera_width=args.camera_width, camera_height=args.camera_height,
                camera_auto_arm=(
                    args.camera_auto_arm
                    if args.camera_auto_arm is not None
                    else args.input == "camera"
                ),
                pico_host=args.pico_host,
                pico_port=args.pico_port,
                pico_auto_arm=(
                    args.pico_auto_arm
                    if args.pico_auto_arm is not None
                    else args.input == "pico"
                ),
                springvr_sdk_root=args.springvr_sdk_root,
                springvr_host=args.springvr_host,
                springvr_port=args.springvr_port,
                springvr_device_id=args.springvr_device_id,
                springvr_launch=(
                    args.springvr_launch
                    if args.springvr_launch is not None
                    else args.input == "springvr"
                ),
                springvr_calibration_path=args.springvr_calibration_path,
                springvr_retarget=args.springvr_retarget,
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
    except (OSError, RuntimeError, ValueError, OverflowError) as exc:
        print(f"error: {exc} hardware_output=false", file=sys.stderr)
        return 1


if __name__ == "__main__":
    raise SystemExit(main())
