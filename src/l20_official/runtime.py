"""MuJoCo, dashboard, glove and tactile orchestration for official L20 control."""

from __future__ import annotations

from dataclasses import dataclass, replace
import json
import math
import multiprocessing
import os
from queue import Empty, Full
import socket
import sys
import time
from typing import Any, Callable
from pathlib import Path

import numpy as np

from l20_sim.mujoco_backend import MujocoBackend

from .arbitration import CommandSmoother, ControlArbiter
from .camera_teleop import CameraWorkerConfig, CameraWorkerUpdate, run_camera_worker
from .dashboard_model import DashboardState
from .frames import ControlMode, RuntimeSnapshot, SafetyEvent, SourceFrame
from .glove import GloveReplay, GloveRetargeter, UdpGloveReceiver
from .pico_frames import PicoFeedback, PicoRetargetResult
from .pico_health import PicoHealthMonitor
from .pico_protocol import PicoHandFrame
from .pico_receiver import PicoUdpReceiver
from .pico_retargeting import PicoHandRetargeter
from .protocol import OfficialCommand20, OfficialL20Mapper
from .springvr_calibration import (
    CalibrationStage,
    SpringVrCalibration,
    SpringVrCalibrationSession,
)
from .springvr_direct_retargeting import (
    SpringVrDirectResult,
    SpringVrDirectRetargeter,
)
from .springvr_frames import SpringVrAction, SpringVrFeedback, SpringVrPreflight
from .springvr_health import SpringVrIntegrityMonitor
from .springvr_launcher import MiigloveLauncher
from .springvr_protocol import SpringVrFrame
from .springvr_receiver import SpringVrUdpReceiver
from .springvr_retargeting import SpringVrRetargeter
from .tactile import ContactSample, SimulatedTactileSource, TactileFrame, TactileReplay
from .timing import DeadlinePacer, bounded_elapsed


SPRINGVR_AUTO_DEVICE_CONFIRMATION_FRAMES = 3
SPRINGVR_AUTO_DEVICE_MAX_GAP_SECONDS = 0.150
SPRINGVR_CALIBRATION_SAMPLE_PERIOD_SECONDS = 1.0 / 30.0
DEFAULT_COMMAND_SMOOTHING_RATE = 600.0
CAMERA_COMMAND_SMOOTHING_RATE = 3000.0
PICO_COMMAND_SMOOTHING_RATE = 3000.0
SPRINGVR_COMMAND_SMOOTHING_RATE = 6000.0


@dataclass(frozen=True, slots=True)
class RuntimeConfig:
    hand: str = "right"
    gui: bool = False
    viewer: bool = False
    input: str = "manual"
    tactile: str = "simulated"
    glove_host: str = "127.0.0.1"
    glove_port: int = 15020
    replay_path: Path | None = None
    tactile_replay_path: Path | None = None
    real_time: bool = False
    camera: str = "0"
    camera_model: Path | None = None
    camera_width: int = 1280
    camera_height: int = 720
    camera_auto_arm: bool = False
    pico_host: str = "0.0.0.0"
    pico_port: int = 15030
    pico_auto_arm: bool = True
    springvr_sdk_root: Path | None = None
    springvr_host: str = "0.0.0.0"
    springvr_port: int = 7652
    springvr_device_id: int | None = None
    springvr_launch: bool = True
    springvr_calibration_path: Path | None = None
    springvr_retarget: str = "direct"

    def __post_init__(self) -> None:
        if self.hand not in {"left", "right"}:
            raise ValueError("hand must be left or right")
        if self.input not in {
            "manual", "glove", "replay", "camera", "ros2", "springvr", "pico"
        }:
            raise ValueError(
                "input must be manual, glove, replay, camera, ros2, springvr or pico"
            )
        if self.tactile not in {"simulated", "replay", "ros2"}:
            raise ValueError("tactile must be simulated, replay or ros2")
        if not 0 <= self.glove_port <= 65535:
            raise ValueError("glove_port must be 0..65535")
        if self.input == "replay" and self.replay_path is None:
            raise ValueError("replay input requires replay_path")
        if self.tactile == "replay" and self.tactile_replay_path is None:
            raise ValueError("replay tactile requires tactile_replay_path")
        if self.camera_width < 1 or self.camera_height < 1:
            raise ValueError("camera dimensions must be positive")
        if not self.pico_host:
            raise ValueError("pico_host must not be empty")
        if not 0 <= self.pico_port <= 65535:
            raise ValueError("pico_port must be 0..65535")
        if not self.springvr_host:
            raise ValueError("springvr_host must not be empty")
        if not 0 <= self.springvr_port <= 65535:
            raise ValueError("springvr_port must be 0..65535")
        if (
            self.springvr_device_id is not None
            and (
                isinstance(self.springvr_device_id, bool)
                or not isinstance(self.springvr_device_id, int)
                or not 1 <= self.springvr_device_id <= 12
            )
        ):
            raise ValueError("springvr_device_id must be an integer in 1..12 or None")
        if self.springvr_retarget not in {"direct", "calibrated"}:
            raise ValueError("springvr_retarget must be direct or calibrated")


@dataclass(frozen=True, slots=True)
class RuntimeResult:
    frames: int
    simulation_time: float
    mapping_profile: str
    hardware_output_enabled: bool
    backend: str
    dashboard_exitcode: int | None
    dashboard_alive: bool
    final_command: OfficialCommand20
    hold: bool
    estopped: bool
    armed: bool = False
    camera_exitcode: int | None = None
    camera_alive: bool = False
    camera_frames: int = 0
    camera_landmark_frames: int = 0
    camera_command_frames: int = 0


@dataclass(frozen=True, slots=True)
class RuntimeQueues:
    snapshots: Any
    events: Any
    control: Any
    camera: Any


def _publish_latest(channel: Any, value: object) -> None:
    try:
        channel.put_nowait(value)
        return
    except Full:
        pass
    try:
        channel.get_nowait()
    except Empty:
        pass
    try:
        channel.put_nowait(value)
    except Full:
        pass


def _default_dashboard_target(queues: RuntimeQueues, state: DashboardState) -> int:
    from .dashboard import run_dashboard

    return run_dashboard(queues, state)


class OfficialRuntime:
    def __init__(
        self,
        config: RuntimeConfig,
        *,
        dashboard_target: Callable[[RuntimeQueues, DashboardState], int] = _default_dashboard_target,
        backend: MujocoBackend | None = None,
        camera_target: Callable[[CameraWorkerConfig, Any, Any], None] = run_camera_worker,
        pico_receiver: PicoUdpReceiver | None = None,
        pico_receiver_factory: Callable[[str, int], PicoUdpReceiver] = PicoUdpReceiver,
        pico_clock: Callable[[], float] = time.perf_counter,
        springvr_receiver: SpringVrUdpReceiver | None = None,
        springvr_launcher: MiigloveLauncher | None = None,
        springvr_receiver_factory: Callable[[str, int], SpringVrUdpReceiver] = SpringVrUdpReceiver,
        springvr_clock: Callable[[], float] = time.perf_counter,
        loop_clock: Callable[[], float] = time.perf_counter,
        loop_sleep: Callable[[float], None] = time.sleep,
    ) -> None:
        self.config = config
        self.dashboard_target = dashboard_target
        self.camera_target = camera_target
        self.backend = backend or MujocoBackend(
            config.hand,
            gui=config.viewer,
            position_kp=20.0 if config.input == "springvr" else 10.0,
            joint_damping=0.7 if config.input == "springvr" else 0.8,
        )
        self.mapper = OfficialL20Mapper.for_hand(config.hand)
        self.safe_command = OfficialCommand20.from_values([255] * 20)
        self.arbiter = ControlArbiter(self.safe_command)
        smoothing_rate = {
            "camera": CAMERA_COMMAND_SMOOTHING_RATE,
            "pico": PICO_COMMAND_SMOOTHING_RATE,
            "springvr": SPRINGVR_COMMAND_SMOOTHING_RATE,
        }.get(config.input, DEFAULT_COMMAND_SMOOTHING_RATE)
        self.smoother = CommandSmoother(
            self.safe_command, max_delta_per_second=smoothing_rate
        )
        mode = {
            "manual": ControlMode.MANUAL,
            "glove": ControlMode.GLOVE,
            "replay": ControlMode.CSV,
            "camera": ControlMode.CAMERA,
            "ros2": ControlMode.ROS2,
            "springvr": ControlMode.SPRINGVR,
            "pico": ControlMode.PICO,
        }[config.input]
        self.arbiter.select_mode(mode, now=0.0)
        if mode in {ControlMode.GLOVE, ControlMode.ROS2}:
            self.arbiter.arm(now=0.0)
        self._camera_auto_arm_pending = mode is ControlMode.CAMERA and config.camera_auto_arm
        self._pico_auto_arm_pending = mode is ControlMode.PICO and config.pico_auto_arm
        self._context = multiprocessing.get_context("spawn")
        self.queues = RuntimeQueues(
            self._context.Queue(maxsize=1), self._context.Queue(), self._context.Queue(maxsize=1),
            self._context.Queue(maxsize=1),
        )
        self.dashboard_process: Any | None = None
        self.camera_queue = self._context.Queue(maxsize=1)
        self.camera_stop = self._context.Event()
        self.camera_process: Any | None = None
        self.last_camera: Any | None = None
        self.camera_updates = 0
        self.camera_landmark_frames = 0
        self.camera_command_frames = 0
        self.glove_receiver: UdpGloveReceiver | None = None
        self.glove_retargeter = GloveRetargeter()
        self.pico_receiver = pico_receiver if config.input == "pico" else None
        self._pico_receiver_factory = pico_receiver_factory
        self._pico_clock = pico_clock
        self.pico_health = PicoHealthMonitor(stale_seconds=0.150)
        self.pico_frame: PicoHandFrame | None = None
        self.pico_command = self.safe_command
        self.pico_retargeter = (
            PicoHandRetargeter(config.hand) if config.input == "pico" else None
        )
        self._pico_result: PicoRetargetResult | None = None
        self._pico_had_valid_frame = False
        self._pico_was_stale = True
        self._pico_last_wall_now = 0.0
        self._pico_source_sequence = 0
        self._pico_actual_q16: tuple[float, ...] = ()
        self.sequence = 0
        self.replay = iter(GloveReplay(config.replay_path)) if config.replay_path else None
        self.tactile_replay = iter(TactileReplay(config.tactile_replay_path)) if config.tactile_replay_path else None
        self.last_tactile: TactileFrame | None = None
        self.springvr_receiver = springvr_receiver
        self._springvr_receiver_factory = springvr_receiver_factory
        self._springvr_clock = springvr_clock
        self._loop_clock = loop_clock
        self._loop_sleep = loop_sleep
        self.springvr_launcher = springvr_launcher
        self.springvr_health = SpringVrIntegrityMonitor(config.hand)
        self.springvr_preflight = SpringVrPreflight(
            False, False, "", False, False, False,
            "SpringVR preflight has not run", "",
        )
        self.springvr_frame: SpringVrFrame | None = None
        self.springvr_command = self.safe_command
        self.springvr_calibration: SpringVrCalibration | None = None
        self.springvr_retargeter: SpringVrRetargeter | None = None
        self.springvr_direct_retargeter = (
            SpringVrDirectRetargeter(config.hand)
            if config.input == "springvr" and config.springvr_retarget == "direct"
            else None
        )
        self._springvr_direct_result: SpringVrDirectResult | None = None
        self.springvr_calibration_stage: CalibrationStage | None = None
        self.springvr_calibration_session: SpringVrCalibrationSession | None = None
        self._springvr_calibration_samples: list[SpringVrFrame] = []
        self._springvr_calibration_next_sample_at: float | None = None
        self._springvr_zero_samples: list[SpringVrFrame] = []
        self._springvr_zero_next_sample_at: float | None = None
        self._springvr_zero_capturing = False
        self._springvr_zero_message = ""
        self._springvr_thumb_samples: list[SpringVrFrame] = []
        self._springvr_thumb_next_sample_at: float | None = None
        self._springvr_thumb_capturing = False
        self._springvr_thumb_message = ""
        self._springvr_captured_stages: set[CalibrationStage] = set()
        self._springvr_active_device_id = config.springvr_device_id
        self._springvr_active_coordinate_space: str | None = None
        self._springvr_device_candidate: tuple[int, str] | None = None
        self._springvr_device_candidate_count = 0
        self._springvr_device_candidate_counter: int | None = None
        self._springvr_device_candidate_received_at: float | None = None
        self._springvr_was_stale = False
        self._springvr_last_wall_now = 0.0
        self._springvr_source_sequence = 0
        self._springvr_actual_q16: tuple[float, ...] = ()

    @staticmethod
    def _with_preflight_message(preflight: SpringVrPreflight, message: str) -> SpringVrPreflight:
        combined = "; ".join(part for part in (preflight.message, message) if part)
        return replace(preflight, message=combined)

    def _start_springvr(self) -> None:
        if self.config.input != "springvr":
            return
        if self.config.springvr_launch:
            launcher = self.springvr_launcher or MiigloveLauncher(self.config.springvr_sdk_root)
            self.springvr_launcher = launcher
            self.springvr_preflight = launcher.check_and_launch()
        if (
            self._bind_springvr_receiver()
            and self.config.springvr_retarget == "calibrated"
        ):
            self._load_springvr_calibration()

    def _bind_springvr_receiver(self) -> bool:
        if self.springvr_receiver is None:
            try:
                self.springvr_receiver = self._springvr_receiver_factory(
                    self.config.springvr_host, self.config.springvr_port
                )
            except OSError as exc:
                self.springvr_preflight = self._with_preflight_message(
                    replace(self.springvr_preflight, udp_bound=False),
                    f"cannot bind SpringVR UDP: {exc}",
                )
                return False
        retained = "; ".join(
            part.strip()
            for part in self.springvr_preflight.message.split(";")
            if part.strip()
            and not part.strip().startswith("cannot bind SpringVR UDP")
            and not part.strip().startswith("SpringVR UDP receive failed")
        )
        self.springvr_preflight = replace(
            self.springvr_preflight, udp_bound=True, message=retained
        )
        return True

    def _default_springvr_calibration_path(self, device_id: int) -> Path:
        local = os.environ.get("LOCALAPPDATA")
        root = Path(local) if local else Path.home() / "AppData" / "Local"
        return root / "L20Control" / "springvr_calibration" / (
            f"device-{device_id}-{self.config.hand}.json"
        )

    def _selected_springvr_calibration_path(self) -> Path | None:
        if self.config.springvr_calibration_path is not None:
            return self.config.springvr_calibration_path
        if self._springvr_active_device_id is None:
            return None
        return self._default_springvr_calibration_path(self._springvr_active_device_id)

    def _invalidate_springvr_calibration(self) -> None:
        self.springvr_calibration = None
        self.springvr_retargeter = None

    def _calibration_identity_error(
        self,
        calibration: SpringVrCalibration,
        frame: SpringVrFrame | None = None,
    ) -> str:
        if calibration.hand != self.config.hand:
            return "SpringVR calibration hand does not match runtime"
        expected_device = self._springvr_active_device_id
        if expected_device is not None and calibration.device_id != expected_device:
            return "SpringVR calibration device does not match active device"
        if frame is not None:
            if frame.device_id != calibration.device_id:
                return "SpringVR frame device does not match calibration"
            if frame.coordinate_space != calibration.coordinate_space:
                return "SpringVR frame coordinate space does not match calibration"
        fingerprint = self.springvr_preflight.sdk_fingerprint
        if self.springvr_preflight.sdk_ok and not fingerprint:
            return "verified SpringVR SDK fingerprint is missing"
        if fingerprint and calibration.sdk_fingerprint != fingerprint:
            return "SpringVR calibration SDK fingerprint does not match verified SDK"
        return ""

    def _load_springvr_calibration(
        self, *, frame: SpringVrFrame | None = None
    ) -> str:
        self._invalidate_springvr_calibration()
        path = self._selected_springvr_calibration_path()
        if path is None or not path.is_file():
            if self.config.springvr_calibration_path is not None:
                self.springvr_preflight = self._with_preflight_message(
                    self.springvr_preflight,
                    f"SpringVR calibration file is missing: {path}",
                )
            return ""
        try:
            calibration = SpringVrCalibration.load(path)
        except (OSError, ValueError) as exc:
            error = f"cannot load SpringVR calibration: {exc}"
            self.springvr_preflight = self._with_preflight_message(
                self.springvr_preflight, error
            )
            return error
        error = self._calibration_identity_error(calibration, frame)
        if error:
            self.springvr_preflight = self._with_preflight_message(
                self.springvr_preflight, error
            )
            return error
        self.springvr_calibration = calibration
        self.springvr_retargeter = SpringVrRetargeter(calibration)
        return ""

    @staticmethod
    def _springvr_presets() -> dict[str, list[float]]:
        path = Path(__file__).resolve().parents[2] / "data" / "official_presets.json"
        try:
            payload = json.loads(path.read_text(encoding="utf-8"))
            presets = payload["presets"]
        except (OSError, UnicodeError, json.JSONDecodeError, KeyError, TypeError) as exc:
            raise ValueError(f"cannot load official SpringVR calibration presets: {exc}") from exc
        if not isinstance(presets, dict):
            raise ValueError("official SpringVR calibration presets must be an object")
        return presets

    def _handle_springvr_action(self, action: SpringVrAction, *, now: float = 0.0) -> None:
        selected = SpringVrAction(action)
        if selected is SpringVrAction.LAUNCH_CHECK:
            self._handle_safety_event(SafetyEvent.DISARM, now=now)
            self._cancel_springvr_zero("open zero cancelled: connection check started")
            self._cancel_springvr_thumb(
                "thumb opposition cancelled: connection check started"
            )
            launcher = self.springvr_launcher or MiigloveLauncher(self.config.springvr_sdk_root)
            self.springvr_launcher = launcher
            udp_bound = self.springvr_preflight.udp_bound
            self.springvr_preflight = replace(
                launcher.check_and_launch(), udp_bound=udp_bound
            )
            if (
                self._bind_springvr_receiver()
                and self.config.springvr_retarget == "calibrated"
            ):
                self._load_springvr_calibration()
        elif selected is SpringVrAction.CHECK_UDP:
            self._handle_safety_event(SafetyEvent.DISARM, now=now)
            if self.springvr_receiver is not None:
                try:
                    self.springvr_receiver.close()
                finally:
                    self.springvr_receiver = None
            self.springvr_frame = None
            self.springvr_command = self.safe_command
            self._springvr_direct_result = None
            self.springvr_health.reset_session()
            self._springvr_calibration_samples = []
            self._springvr_calibration_next_sample_at = None
            self._cancel_springvr_zero("open zero cancelled: UDP recheck started")
            self._cancel_springvr_thumb(
                "thumb opposition cancelled: UDP recheck started"
            )
            self._springvr_active_device_id = self.config.springvr_device_id
            self._springvr_active_coordinate_space = None
            self._springvr_device_candidate = None
            self._springvr_device_candidate_count = 0
            self._springvr_device_candidate_counter = None
            self._springvr_device_candidate_received_at = None
            self.springvr_preflight = replace(
                self.springvr_preflight,
                udp_bound=False,
                message="正在重新绑定 UDP",
            )
            if self._bind_springvr_receiver():
                self.springvr_preflight = self._with_preflight_message(
                    self.springvr_preflight, "等待有效姿态帧"
                )
        elif selected in {
            SpringVrAction.CAPTURE_OPEN_ZERO,
            SpringVrAction.CAPTURE_THUMB_OPPOSITION,
            SpringVrAction.RESET_DIRECT_ZERO,
        }:
            self._handle_safety_event(SafetyEvent.DISARM, now=now)
            if (
                self.config.springvr_retarget != "direct"
                or self.springvr_direct_retargeter is None
            ):
                self._springvr_zero_message = "direct mode only"
                return
            self._springvr_zero_samples = []
            self._springvr_zero_next_sample_at = None
            if selected is SpringVrAction.CAPTURE_OPEN_ZERO:
                self._cancel_springvr_thumb()
                self._springvr_zero_capturing = True
                self._springvr_zero_message = "capturing open zero"
            elif selected is SpringVrAction.CAPTURE_THUMB_OPPOSITION:
                self._springvr_zero_capturing = False
                if self.springvr_direct_retargeter.neutral_source != "session_open_zero":
                    self._springvr_thumb_message = (
                        "thumb opposition requires session open zero first"
                    )
                    return
                self._springvr_thumb_samples = []
                self._springvr_thumb_next_sample_at = None
                self._springvr_thumb_capturing = True
                self._springvr_thumb_message = "capturing held thumb opposition"
            else:
                self._springvr_zero_capturing = False
                self._cancel_springvr_thumb()
                self.springvr_direct_retargeter.reset_sdk_default()
                self._springvr_direct_result = None
                self.springvr_command = self.safe_command
                self._springvr_zero_message = "SDK default restored"
        elif selected is SpringVrAction.CAPTURE_OPEN:
            self._handle_safety_event(SafetyEvent.DISARM, now=now)
            self.springvr_calibration = None
            self.springvr_retargeter = None
            self._springvr_captured_stages.clear()
            try:
                self.springvr_calibration_session = SpringVrCalibrationSession(
                    self.config.hand, self._springvr_presets()
                )
            except ValueError as exc:
                self.springvr_preflight = self._with_preflight_message(
                    self.springvr_preflight, str(exc)
                )
                return
            self.springvr_calibration_stage = CalibrationStage.OPEN
            self._springvr_calibration_samples = []
            self._springvr_calibration_next_sample_at = None
        elif selected is SpringVrAction.CAPTURE_FIST:
            self._handle_safety_event(SafetyEvent.DISARM, now=now)
            if CalibrationStage.OPEN not in self._springvr_captured_stages:
                self.springvr_preflight = self._with_preflight_message(
                    self.springvr_preflight,
                    "capture open calibration before fist",
                )
                return
            self.springvr_calibration_stage = CalibrationStage.FIST
            self._springvr_calibration_samples = []
            self._springvr_calibration_next_sample_at = None
        elif selected is SpringVrAction.CAPTURE_SIDE:
            self._handle_safety_event(SafetyEvent.DISARM, now=now)
            if CalibrationStage.FIST not in self._springvr_captured_stages:
                self.springvr_preflight = self._with_preflight_message(
                    self.springvr_preflight,
                    "capture fist calibration before side",
                )
                return
            self.springvr_calibration_stage = CalibrationStage.SIDE
            self._springvr_calibration_samples = []
            self._springvr_calibration_next_sample_at = None

    def _capture_springvr_frames(self, frames: list[SpringVrFrame]) -> None:
        stage = self.springvr_calibration_stage
        session = self.springvr_calibration_session
        if stage is None or session is None or not frames:
            return
        required = 60 if stage is CalibrationStage.SIDE else 30
        for frame in frames:
            next_sample_at = self._springvr_calibration_next_sample_at
            if next_sample_at is not None:
                if frame.received_at < next_sample_at and not math.isclose(
                    frame.received_at,
                    next_sample_at,
                    rel_tol=1e-9,
                    abs_tol=1e-9,
                ):
                    continue
            self._springvr_calibration_samples.append(frame)
            if next_sample_at is None:
                self._springvr_calibration_next_sample_at = (
                    frame.received_at + SPRINGVR_CALIBRATION_SAMPLE_PERIOD_SECONDS
                )
            else:
                elapsed = max(0.0, frame.received_at - next_sample_at)
                periods = (
                    math.floor(elapsed / SPRINGVR_CALIBRATION_SAMPLE_PERIOD_SECONDS)
                    + 1
                )
                self._springvr_calibration_next_sample_at = (
                    next_sample_at
                    + periods * SPRINGVR_CALIBRATION_SAMPLE_PERIOD_SECONDS
                )
            if len(self._springvr_calibration_samples) >= required:
                break
        if len(self._springvr_calibration_samples) < required:
            return
        samples = tuple(self._springvr_calibration_samples[:required])
        self._springvr_calibration_samples = []
        self._springvr_calibration_next_sample_at = None
        try:
            session.capture(stage, samples)
            self._springvr_captured_stages.add(stage)
            self.springvr_calibration_stage = None
            if stage is CalibrationStage.SIDE:
                last = samples[-1]
                fingerprint = self.springvr_preflight.sdk_fingerprint
                if not fingerprint:
                    raise ValueError("verified SpringVR SDK fingerprint is required")
                calibration = session.finish(
                    device_id=last.device_id,
                    coordinate_space=last.coordinate_space,
                    sdk_fingerprint=fingerprint,
                )
                path = self._selected_springvr_calibration_path()
                if path is None:
                    path = self._default_springvr_calibration_path(last.device_id)
                calibration.save(path)
                self.springvr_calibration = calibration
                self.springvr_retargeter = SpringVrRetargeter(calibration)
        except (OSError, ValueError) as exc:
            self.springvr_preflight = self._with_preflight_message(
                self.springvr_preflight,
                f"SpringVR {stage.value} calibration failed: {exc}",
            )

    def _capture_springvr_zero_frames(self, frames: list[SpringVrFrame]) -> None:
        direct = self.springvr_direct_retargeter
        if not self._springvr_zero_capturing or direct is None or not frames:
            return
        for frame in frames:
            next_sample_at = self._springvr_zero_next_sample_at
            if next_sample_at is not None:
                if frame.received_at < next_sample_at and not math.isclose(
                    frame.received_at,
                    next_sample_at,
                    rel_tol=1e-9,
                    abs_tol=1e-9,
                ):
                    continue
            self._springvr_zero_samples.append(frame)
            if next_sample_at is None:
                self._springvr_zero_next_sample_at = (
                    frame.received_at + SPRINGVR_CALIBRATION_SAMPLE_PERIOD_SECONDS
                )
            else:
                elapsed = max(0.0, frame.received_at - next_sample_at)
                periods = (
                    math.floor(elapsed / SPRINGVR_CALIBRATION_SAMPLE_PERIOD_SECONDS)
                    + 1
                )
                self._springvr_zero_next_sample_at = (
                    next_sample_at
                    + periods * SPRINGVR_CALIBRATION_SAMPLE_PERIOD_SECONDS
                )
            if len(self._springvr_zero_samples) >= 30:
                break
        if len(self._springvr_zero_samples) < 30:
            return
        samples = tuple(self._springvr_zero_samples[:30])
        self._springvr_zero_samples = []
        self._springvr_zero_next_sample_at = None
        self._springvr_zero_capturing = False
        try:
            direct.apply_open_zero(samples)
        except ValueError as exc:
            self._springvr_zero_message = f"open zero failed: {exc}"
        else:
            self._springvr_zero_message = "open zero applied for this session"

    def _cancel_springvr_zero(self, message: str = "") -> None:
        was_capturing = self._springvr_zero_capturing
        self._springvr_zero_samples = []
        self._springvr_zero_next_sample_at = None
        self._springvr_zero_capturing = False
        if was_capturing and message:
            self._springvr_zero_message = message

    def _capture_springvr_thumb_frames(self, frames: list[SpringVrFrame]) -> None:
        direct = self.springvr_direct_retargeter
        if not self._springvr_thumb_capturing or direct is None or not frames:
            return
        for frame in frames:
            next_sample_at = self._springvr_thumb_next_sample_at
            if next_sample_at is not None and frame.received_at < next_sample_at and not math.isclose(
                frame.received_at,
                next_sample_at,
                rel_tol=1e-9,
                abs_tol=1e-9,
            ):
                continue
            self._springvr_thumb_samples.append(frame)
            if next_sample_at is None:
                self._springvr_thumb_next_sample_at = (
                    frame.received_at + SPRINGVR_CALIBRATION_SAMPLE_PERIOD_SECONDS
                )
            else:
                elapsed = max(0.0, frame.received_at - next_sample_at)
                periods = (
                    math.floor(elapsed / SPRINGVR_CALIBRATION_SAMPLE_PERIOD_SECONDS)
                    + 1
                )
                self._springvr_thumb_next_sample_at = (
                    next_sample_at
                    + periods * SPRINGVR_CALIBRATION_SAMPLE_PERIOD_SECONDS
                )
            if len(self._springvr_thumb_samples) >= 30:
                break
        if len(self._springvr_thumb_samples) < 30:
            return
        samples = tuple(self._springvr_thumb_samples[:30])
        self._springvr_thumb_samples = []
        self._springvr_thumb_next_sample_at = None
        self._springvr_thumb_capturing = False
        try:
            direct.apply_thumb_opposition(samples)
        except ValueError as exc:
            self._springvr_thumb_message = f"thumb opposition failed: {exc}"
        else:
            self._springvr_thumb_message = (
                "thumb opposition applied for this session"
            )

    def _cancel_springvr_thumb(self, message: str = "") -> None:
        was_capturing = self._springvr_thumb_capturing
        self._springvr_thumb_samples = []
        self._springvr_thumb_next_sample_at = None
        self._springvr_thumb_capturing = False
        if was_capturing and message:
            self._springvr_thumb_message = message

    def _springvr_can_arm(self) -> bool:
        health = self.springvr_health.snapshot(self._springvr_last_wall_now)
        preflight = self.springvr_preflight
        common_ready = (
            preflight.sdk_ok
            and preflight.usb_ok
            and (preflight.miiglove_running or preflight.launched)
            and preflight.udp_bound
            and self.springvr_frame is not None
            and not health.stale
        )
        if not common_ready:
            return False
        if self.config.springvr_retarget == "direct":
            return (
                self.springvr_direct_retargeter is not None
                and self._springvr_direct_result is not None
                and len(self._springvr_direct_result.joints) == 16
            )
        return (
            self.springvr_calibration is not None
            and self.springvr_retargeter is not None
            and not self._calibration_identity_error(
                self.springvr_calibration, self.springvr_frame
            )
            and health.complete
        )

    def _start_dashboard(self) -> None:
        if not self.config.gui:
            return
        self.dashboard_process = self._context.Process(
            target=self.dashboard_target,
            args=(
                self.queues,
                DashboardState.initial(self.config.hand, input_mode=self.config.input),
            ),
            name="l20-official-dashboard",
        )
        self.dashboard_process.start()

    def _start_pico(self) -> None:
        if self.config.input != "pico" or self.pico_receiver is not None:
            return
        self.pico_receiver = self._pico_receiver_factory(
            self.config.pico_host, self.config.pico_port
        )

    def _start_camera(self) -> None:
        if self.config.input != "camera":
            return
        root = Path(__file__).resolve().parents[2]
        worker_config = CameraWorkerConfig(
            hand=self.config.hand,
            source=self.config.camera,
            model_path=self.config.camera_model or root / "assets" / "models" / "hand_landmarker.task",
            width=self.config.camera_width,
            height=self.config.camera_height,
            project_root=root,
        )
        self.camera_process = self._context.Process(
            target=self.camera_target,
            args=(worker_config, self.camera_queue, self.camera_stop),
            name="l20-camera-teleop",
        )
        self.camera_process.start()

    def _poll_camera(self, now: float) -> None:
        latest: CameraWorkerUpdate | None = None
        while True:
            try:
                item = self.camera_queue.get_nowait()
            except Empty:
                break
            if isinstance(item, CameraWorkerUpdate):
                latest = item
        if latest is None:
            return
        self.camera_updates += 1
        self.last_camera = latest.display
        if latest.display is not None and latest.display.landmark_count == 21:
            self.camera_landmark_frames += 1
        if latest.display is not None:
            _publish_latest(self.queues.camera, latest.display)
        if latest.fatal:
            self._handle_safety_event(SafetyEvent.DISARM, now=now)
            return
        if latest.command_frame is not None:
            self.camera_command_frames += 1
            frame = latest.command_frame
            if self._camera_auto_arm_pending and not self.arbiter.estopped:
                self.arbiter.arm(now=now)
                self._camera_auto_arm_pending = False
            self.arbiter.ingest(SourceFrame(now, frame.sequence, "camera", frame.hand, frame.command))

    def _poll_pico(self, now: float, *, wall_now: float) -> None:
        self._pico_last_wall_now = wall_now
        receiver = self.pico_receiver
        latest: tuple[PicoHandFrame, PicoRetargetResult] | None = None
        if receiver is not None:
            while True:
                try:
                    frame = receiver.receive_once(timeout=0.0)
                except (BlockingIOError, TimeoutError, socket.timeout):
                    break
                except ValueError as exc:
                    self.pico_health.reject(str(exc))
                    self._pico_result = None
                    latest = None
                    self._handle_safety_event(SafetyEvent.DISARM, now=now)
                    continue
                except OSError as exc:
                    message = f"PICO UDP receive failed: {exc}"
                    self.pico_health.reject(message)
                    self._pico_result = None
                    latest = None
                    self._handle_safety_event(SafetyEvent.DISARM, now=now)
                    try:
                        receiver.close()
                    finally:
                        self.pico_receiver = None
                    break
                if frame is None:
                    continue
                if frame.hand != self.config.hand:
                    self.pico_health.reject(
                        f"PICO frame hand {frame.hand!r} does not match selected "
                        f"hand {self.config.hand!r}"
                    )
                    continue
                if not frame.tracked:
                    accepted = self.pico_health.tracking_lost(frame)
                    if accepted:
                        self.pico_frame = frame
                    self._pico_result = None
                    latest = None
                    if not accepted or self._pico_had_valid_frame:
                        self._handle_safety_event(SafetyEvent.DISARM, now=now)
                    continue
                retargeter = self.pico_retargeter
                if retargeter is None:
                    self.pico_health.reject("PICO retargeter is unavailable")
                    self._pico_result = None
                    latest = None
                    self._handle_safety_event(SafetyEvent.DISARM, now=now)
                    continue
                try:
                    result = retargeter.map(frame)
                except ValueError as exc:
                    self.pico_health.reject(str(exc))
                    self._pico_result = None
                    latest = None
                    self._handle_safety_event(SafetyEvent.DISARM, now=now)
                    continue
                if not self.pico_health.accept(frame):
                    self._pico_result = None
                    latest = None
                    self._handle_safety_event(SafetyEvent.DISARM, now=now)
                    continue
                self.pico_frame = frame
                self.pico_command = result.command
                self._pico_result = result
                self._pico_had_valid_frame = True
                latest = (frame, result)
        stale = self.pico_health.snapshot(wall_now).stale
        if (
            stale
            and self._pico_had_valid_frame
            and (not self._pico_was_stale or latest is not None)
        ):
            self._handle_safety_event(SafetyEvent.DISARM, now=now)
        elif latest is not None:
            frame, result = latest
            if self._pico_auto_arm_pending and not self.arbiter.estopped:
                self.arbiter.arm(now=now)
                self._pico_auto_arm_pending = False
            self._pico_source_sequence += 1
            self.arbiter.ingest(
                SourceFrame(
                    now,
                    self._pico_source_sequence,
                    "pico",
                    frame.hand,
                    result.command,
                )
            )
        self._pico_was_stale = stale

    def _pico_can_arm(self) -> bool:
        frame = self.pico_frame
        health = self.pico_health.snapshot(self._pico_last_wall_now)
        return (
            self.pico_receiver is not None
            and frame is not None
            and frame.hand == self.config.hand
            and frame.tracked
            and health.tracked
            and not health.stale
            and self._pico_result is not None
        )

    def _pico_feedback(self, *, wall_now: float) -> PicoFeedback:
        health = self.pico_health.snapshot(wall_now)
        receiver = self.pico_receiver
        address = (
            receiver.address
            if receiver is not None
            else (self.config.pico_host, self.config.pico_port)
        )
        result = self._pico_result
        udp_ok = receiver is not None
        source_ok = health.source is not None
        hand_ok = self.pico_frame is not None and self.pico_frame.hand == self.config.hand
        tracking_ok = health.tracked and not health.stale
        mapping_ok = result is not None
        ready = udp_ok and source_ok and hand_ok and tracking_ok and mapping_ok
        if not udp_ok:
            status_message = "PICO UDP receiver is not bound"
        elif not source_ok:
            status_message = "waiting for PICO headset"
        elif health.last_error:
            status_message = health.last_error
        elif health.stale:
            status_message = "PICO pose stream is stale"
        elif not health.tracked:
            status_message = "PICO hand tracking is lost"
        elif not mapping_ok:
            status_message = "waiting for valid PICO mapping"
        else:
            status_message = "PICO hand tracking ready"
        integrity_checks = (
            ("udp", udp_ok, f"{address[0]}:{address[1]}"),
            ("source", source_ok, str(health.source or "")),
            ("hand", hand_ok, self.config.hand),
            ("tracking", tracking_ok, health.last_error),
            ("mapping", mapping_ok, health.last_error),
        )
        frame = self.pico_frame
        return PicoFeedback(
            selected_hand=self.config.hand,
            listen_address=(str(address[0]), int(address[1])),
            frame=frame,
            health=health,
            command=self.pico_command,
            target_q16=tuple(self.mapper.to_q16(self.pico_command).values()),
            actual_q16=self._pico_actual_q16,
            valid_joint_count=frame.joint_mask.bit_count() if frame is not None else 0,
            ready=ready,
            status_message=status_message,
            integrity_checks=integrity_checks,
            joint_metrics=result.joints if result is not None else (),
            finger_flexion=result.finger_flexion if result is not None else (),
            lateral=result.lateral if result is not None else (),
        )

    def _handle_safety_event(self, event: SafetyEvent, *, now: float) -> None:
        selected = SafetyEvent(event)
        if selected is SafetyEvent.ARM and self.arbiter.estopped:
            return
        if (
            selected is SafetyEvent.ARM
            and self.config.input == "springvr"
            and not self._springvr_can_arm()
        ):
            self.arbiter.handle(SafetyEvent.DISARM, now=now)
            return
        if (
            selected is SafetyEvent.ARM
            and self.config.input == "pico"
            and not self._pico_can_arm()
        ):
            self.arbiter.handle(SafetyEvent.DISARM, now=now)
            return
        if selected in {
            SafetyEvent.HOLD,
            SafetyEvent.DISARM,
            SafetyEvent.ESTOP,
            SafetyEvent.RESET_ESTOP,
        }:
            self._camera_auto_arm_pending = False
            self._pico_auto_arm_pending = False
        self.arbiter.handle(selected, now=now)

    def _drain_events(self, now: float) -> None:
        while True:
            try:
                event = self.queues.events.get_nowait()
            except Empty:
                return
            try:
                springvr_action = SpringVrAction(event)
            except (TypeError, ValueError):
                self._handle_safety_event(SafetyEvent(event), now=now)
            else:
                self._handle_springvr_action(springvr_action, now=now)

    def _drain_manual(self, now: float) -> None:
        latest: OfficialCommand20 | None = None
        while True:
            try:
                item = self.queues.control.get_nowait()
            except Empty:
                break
            if isinstance(item, OfficialCommand20):
                latest = item
        if latest is not None and self.config.input == "manual":
            self.sequence += 1
            self.arbiter.ingest(SourceFrame(now, self.sequence, "manual", self.config.hand, latest))

    def _poll_glove(self, now: float) -> None:
        if self.glove_receiver is None:
            return
        try:
            raw = self.glove_receiver.receive_once(timeout=0.0)
        except (BlockingIOError, TimeoutError, socket.timeout):
            return
        if raw.hand != self.config.hand:
            return
        command = self.glove_retargeter.map(raw)
        self.arbiter.ingest(SourceFrame(now, raw.sequence, "glove", raw.hand, command))

    def _poll_springvr(self, now: float, *, wall_now: float) -> None:
        receiver = self.springvr_receiver
        accepted_frames: list[SpringVrFrame] = []
        health_before = self.springvr_health.snapshot(wall_now)
        reset_session = health_before.stale and health_before.last_counter is not None
        disarmed_for_stale = False
        if (
            health_before.stale
            and health_before.last_counter is not None
            and not self._springvr_was_stale
        ):
            self._springvr_calibration_samples = []
            self._springvr_calibration_next_sample_at = None
            self._cancel_springvr_zero("open zero failed: UDP stream became stale")
            self._cancel_springvr_thumb(
                "thumb opposition failed: UDP stream became stale"
            )
            self._handle_safety_event(SafetyEvent.DISARM, now=now)
            disarmed_for_stale = True
        if receiver is not None:
            while True:
                try:
                    frame = receiver.receive_once(timeout=0.0)
                except (BlockingIOError, TimeoutError, socket.timeout):
                    break
                except ValueError as exc:
                    reason = str(exc)
                    self.springvr_health.reject(
                        reason,
                        category=(
                            "quaternion"
                            if "quaternion" in reason.casefold()
                            else "protocol"
                        ),
                    )
                    continue
                except OSError as exc:
                    message = f"SpringVR UDP receive failed: {exc}"
                    self.springvr_health.reject(message)
                    try:
                        receiver.close()
                    finally:
                        self.springvr_receiver = None
                        self.springvr_preflight = self._with_preflight_message(
                            replace(self.springvr_preflight, udp_bound=False), message
                        )
                    break
                if frame.command != 0:
                    self.springvr_health.reject(
                        f"SpringVR command {frame.command} is not a pose frame"
                    )
                    continue
                expected_device = self._springvr_active_device_id
                if expected_device is None:
                    candidate = (frame.device_id, frame.coordinate_space)
                    previous_counter = self._springvr_device_candidate_counter
                    previous_received_at = self._springvr_device_candidate_received_at
                    counter_delta = (
                        0
                        if previous_counter is None
                        else (frame.counter - previous_counter) & 0xFFFFFFFF
                    )
                    counter_advances = previous_counter is None or (
                        1 <= counter_delta <= 0x7FFFFFFF
                    )
                    time_advances = previous_received_at is None or (
                        frame.received_at > previous_received_at
                        and frame.received_at - previous_received_at
                        < SPRINGVR_AUTO_DEVICE_MAX_GAP_SECONDS
                        and not math.isclose(
                            frame.received_at - previous_received_at,
                            SPRINGVR_AUTO_DEVICE_MAX_GAP_SECONDS,
                            rel_tol=1e-12,
                            abs_tol=1e-12,
                        )
                    )
                    if (
                        candidate != self._springvr_device_candidate
                        or not counter_advances
                        or not time_advances
                    ):
                        self._springvr_device_candidate = candidate
                        self._springvr_device_candidate_count = 1
                    else:
                        self._springvr_device_candidate_count += 1
                    self._springvr_device_candidate_counter = frame.counter
                    self._springvr_device_candidate_received_at = frame.received_at
                    if (
                        self._springvr_device_candidate_count
                        < SPRINGVR_AUTO_DEVICE_CONFIRMATION_FRAMES
                    ):
                        continue
                    self._springvr_active_device_id = frame.device_id
                    self._springvr_active_coordinate_space = frame.coordinate_space
                    self._springvr_device_candidate = None
                    self._springvr_device_candidate_count = 0
                    self._springvr_device_candidate_counter = None
                    self._springvr_device_candidate_received_at = None
                    if self.config.springvr_retarget == "calibrated":
                        calibration_error = self._load_springvr_calibration(frame=frame)
                        if calibration_error:
                            self.springvr_health.reject(calibration_error)
                            continue
                    expected_device = frame.device_id
                if frame.device_id != expected_device:
                    self._cancel_springvr_thumb(
                        "thumb opposition failed: device_id changed"
                    )
                    self.springvr_health.reject(
                        f"SpringVR device {frame.device_id} does not match {expected_device}"
                    )
                    continue
                if self._springvr_active_coordinate_space is None:
                    self._springvr_active_coordinate_space = frame.coordinate_space
                elif frame.coordinate_space != self._springvr_active_coordinate_space:
                    self._cancel_springvr_thumb(
                        "thumb opposition failed: coordinate space changed"
                    )
                    self.springvr_health.reject(
                        "SpringVR coordinate space does not match the locked stream"
                    )
                    continue
                if (
                    self.config.springvr_retarget == "calibrated"
                    and self.springvr_calibration is not None
                ):
                    calibration_error = self._calibration_identity_error(
                        self.springvr_calibration, frame
                    )
                    if calibration_error:
                        self._invalidate_springvr_calibration()
                        self.springvr_health.reject(calibration_error)
                        continue
                if reset_session:
                    self.springvr_health.reset_session()
                    reset_session = False
                if not self.springvr_health.accept(frame):
                    continue
                accepted_frames.append(frame)
        self._capture_springvr_frames(accepted_frames)
        self._capture_springvr_zero_frames(accepted_frames)
        self._capture_springvr_thumb_frames(accepted_frames)
        if accepted_frames:
            frame = accepted_frames[-1]
            self.springvr_frame = frame
            if self.config.springvr_retarget == "direct":
                direct = self.springvr_direct_retargeter
                if direct is not None:
                    try:
                        result = direct.map(frame)
                    except ValueError as exc:
                        self._springvr_direct_result = None
                        self.springvr_health.reject(str(exc))
                    else:
                        self._springvr_direct_result = result
                        self.springvr_command = result.command
                        self._springvr_source_sequence += 1
                        self.arbiter.ingest(
                            SourceFrame(
                                now,
                                self._springvr_source_sequence,
                                "springvr",
                                self.config.hand,
                                result.command,
                            )
                        )
            elif self.springvr_retargeter is not None:
                try:
                    command = self.springvr_retargeter.map(frame)
                except ValueError as exc:
                    self.springvr_health.reject(str(exc))
                else:
                    self.springvr_command = command
                    self._springvr_source_sequence += 1
                    self.arbiter.ingest(
                        SourceFrame(
                            now,
                            self._springvr_source_sequence,
                            "springvr",
                            self.config.hand,
                            command,
                        )
                    )
        self._springvr_last_wall_now = wall_now
        stale = self.springvr_health.snapshot(wall_now).stale
        if stale and not self._springvr_was_stale and not disarmed_for_stale:
            self._springvr_calibration_samples = []
            self._springvr_calibration_next_sample_at = None
            self._cancel_springvr_zero("open zero failed: UDP stream became stale")
            self._cancel_springvr_thumb(
                "thumb opposition failed: UDP stream became stale"
            )
            self._handle_safety_event(SafetyEvent.DISARM, now=now)
        self._springvr_was_stale = stale

    def _springvr_feedback(self, *, wall_now: float) -> SpringVrFeedback:
        health = self.springvr_health.snapshot(wall_now)
        preflight = self.springvr_preflight
        protocol_ok = self.springvr_frame is not None and health.valid > 0 and not health.stale
        common_checks = (
            ("sdk", preflight.sdk_ok, preflight.message),
            ("usb", preflight.usb_ok, preflight.driver),
            (
                "miiglove",
                preflight.miiglove_running or preflight.launched,
                preflight.message,
            ),
            ("udp", preflight.udp_bound, preflight.message),
            ("protocol", protocol_ok, health.last_error),
        )
        if self.config.springvr_retarget == "direct":
            result = self._springvr_direct_result
            mapping_ready = self.springvr_direct_retargeter is not None and result is not None
            joint_data_ok = (
                result is not None
                and len(result.joints) == 16
                and all(math.isfinite(item.normalized) for item in result.joints)
            )
            integrity_checks = common_checks + (
                ("mapping", mapping_ready, ""),
                ("joint_data", joint_data_ok, ""),
            )
            mapping_message = (
                "direct SDK mapping ready"
                if mapping_ready
                else "waiting for a valid SDK pose frame"
            )
            zero_status = (
                "capturing"
                if self._springvr_zero_capturing
                else (
                    self.springvr_direct_retargeter.neutral_source
                    if self.springvr_direct_retargeter is not None
                    else "sdk_default"
                )
            )
            thumb_alignment_status = (
                "capturing"
                if self._springvr_thumb_capturing
                else (
                    self.springvr_direct_retargeter.thumb_alignment_source
                    if self.springvr_direct_retargeter is not None
                    else "hand_default"
                )
            )
        else:
            result = None
            mapping_ready = self.springvr_calibration is not None
            integrity_checks = common_checks + (
                ("calibration", mapping_ready, ""),
                ("motion", health.complete, ""),
            )
            mapping_message = (
                "calibration ready" if mapping_ready else "calibration required"
            )
            zero_status = ""
            thumb_alignment_status = ""
        target_q16 = tuple(self.mapper.to_q16(self.springvr_command).values())
        return SpringVrFeedback(
            preflight,
            self.springvr_frame,
            health,
            self.springvr_calibration_stage.value if self.springvr_calibration_stage else "",
            mapping_ready,
            self.springvr_command,
            target_q16,
            self._springvr_actual_q16,
            integrity_checks,
            mapping_mode=self.config.springvr_retarget,
            mapping_ready=mapping_ready,
            mapping_message=mapping_message,
            zero_status=zero_status,
            zero_message=self._springvr_zero_message,
            joint_metrics=result.joints if result is not None else (),
            finger_flexion=result.finger_flexion if result is not None else (),
            lateral=result.lateral if result is not None else (),
            thumb_alignment_status=thumb_alignment_status,
            thumb_alignment_message=self._springvr_thumb_message,
        )

    def _poll_replay(self, now: float) -> None:
        if self.replay is None:
            return
        try:
            raw = next(self.replay)
        except StopIteration:
            self.replay = None
            return
        self.sequence += 1
        command = self.glove_retargeter.map(raw)
        self.arbiter.ingest(SourceFrame(now, self.sequence, "csv", self.config.hand, command))

    def _contact_samples(self) -> list[ContactSample]:
        model, data = self.backend.model, self.backend.data
        if model is None or data is None:
            return []
        mujoco = self.backend._module()
        force = np.zeros(6, dtype=float)
        samples: list[ContactSample] = []
        for index in range(int(data.ncon)):
            contact = data.contact[index]
            mujoco.mj_contactForce(model, data, index, force)
            if force[0] <= 0:
                continue
            for geom_id in (int(contact.geom1), int(contact.geom2)):
                body_id = int(model.geom_bodyid[geom_id])
                body_name = mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_BODY, body_id) or ""
                finger = next((name for name in ("thumb", "index", "middle", "ring", "little") if body_name.startswith(name)), None)
                if finger is None or "link" not in body_name:
                    continue
                rotation = np.asarray(data.xmat[body_id]).reshape(3, 3)
                local = rotation.T @ (np.asarray(contact.pos) - np.asarray(data.xpos[body_id]))
                u = min(1.0, max(0.0, 0.5 + float(local[0]) / 0.04))
                v = min(1.0, max(0.0, 0.5 + float(local[1]) / 0.08))
                samples.append(ContactSample(finger, u, v, float(force[0])))
                break
        return samples

    def _shutdown_dashboard(self) -> tuple[int | None, bool]:
        process = self.dashboard_process
        if process is None:
            return None, False
        _publish_latest(self.queues.snapshots, None)
        process.join(timeout=3.0)
        if process.is_alive():
            process.terminate()
            process.join(timeout=1.0)
        return process.exitcode, process.is_alive()

    def _shutdown_camera(self) -> tuple[int | None, bool]:
        process = self.camera_process
        if process is None:
            return None, False
        self.camera_stop.set()
        process.join(timeout=3.0)
        if process.is_alive():
            process.terminate()
            process.join(timeout=1.0)
        return process.exitcode, process.is_alive()

    def run(
        self, *, max_frames: int | None = None, max_camera_frames: int | None = None
    ) -> RuntimeResult:
        if max_frames is not None and max_frames < 1:
            raise ValueError("max_frames must be positive or None")
        if max_camera_frames is not None and max_camera_frames < 1:
            raise ValueError("max_camera_frames must be positive or None")
        if max_camera_frames is not None and self.config.input != "camera":
            raise ValueError("max_camera_frames requires camera input")
        frames = 0
        final_time = 0.0
        last_decision = self.arbiter.tick(0.0)
        camera_exitcode: int | None = None
        camera_alive = False
        exitcode: int | None = None
        alive = False
        try:
            self._start_pico()
            self._start_springvr()
            self._start_dashboard()
            self._start_camera()
            if self.config.input == "glove":
                self.glove_receiver = UdpGloveReceiver(
                    self.config.glove_host, self.config.glove_port
                )
            self.backend.load()
            previous_loop_wall = self._loop_clock()
            pacer = DeadlinePacer(
                self.backend.time_step,
                clock=self._loop_clock,
                sleep=self._loop_sleep,
            )
            if self.config.real_time:
                pacer.reset()
            while max_frames is None or frames < max_frames:
                if self.dashboard_process is not None and not self.dashboard_process.is_alive():
                    break
                keys = self.backend.poll_keys()
                if "q" in keys:
                    break
                if "e" in keys:
                    self._handle_safety_event(SafetyEvent.ESTOP, now=final_time)
                now = float(self.backend.data.time) if self.backend.data is not None else frames * self.backend.time_step
                self._drain_events(now)
                self._drain_manual(now)
                self._poll_glove(now)
                if self.config.input == "pico":
                    self._poll_pico(now, wall_now=self._pico_clock())
                if self.config.input == "springvr":
                    self._poll_springvr(now, wall_now=self._springvr_clock())
                self._poll_replay(now)
                self._poll_camera(now)
                last_decision = self.arbiter.tick(now)
                if last_decision.estopped or last_decision.hold:
                    self.backend.hold()
                else:
                    current_loop_wall = self._loop_clock()
                    smooth_dt = (
                        bounded_elapsed(
                            previous_loop_wall,
                            current_loop_wall,
                            minimum=self.backend.time_step,
                        )
                        if self.config.real_time
                        else self.backend.time_step
                    )
                    previous_loop_wall = current_loop_wall
                    smooth = self.smoother.apply(
                        last_decision.command, dt=smooth_dt
                    )
                    self.backend.command(self.mapper.to_q21(smooth))
                if not last_decision.estopped:
                    self.backend.step()
                state = self.backend.get_state()
                self._springvr_actual_q16 = tuple(
                    state.positions[name]
                    for name in self.mapper.to_q16(self.springvr_command)
                    if name in state.positions
                )
                self._pico_actual_q16 = tuple(
                    state.positions[name]
                    for name in self.mapper.to_q16(self.pico_command)
                    if name in state.positions
                )
                final_time = state.simulation_time
                tactile: TactileFrame | None = None
                if self.config.tactile == "simulated":
                    tactile = SimulatedTactileSource().project(
                        self._contact_samples(), self.config.hand, final_time
                    )
                elif self.config.tactile == "replay":
                    if self.tactile_replay is not None:
                        try:
                            self.last_tactile = next(self.tactile_replay)
                        except StopIteration:
                            self.tactile_replay = None
                    tactile = self.last_tactile
                if tactile is not None:
                    self.last_tactile = tactile
                _publish_latest(
                    self.queues.snapshots,
                    RuntimeSnapshot(
                        final_time,
                        last_decision.command,
                        self.last_tactile,
                        None,
                        armed=last_decision.armed,
                        hold=last_decision.hold,
                        estopped=last_decision.estopped,
                        input_mode=last_decision.mode.value,
                        springvr=(
                            self._springvr_feedback(wall_now=self._springvr_clock())
                            if self.config.input == "springvr"
                            else None
                        ),
                        pico=(
                            self._pico_feedback(wall_now=self._pico_clock())
                            if self.config.input == "pico"
                            else None
                        ),
                    ),
                )
                frames += 1
                if max_camera_frames is not None and self.camera_updates >= max_camera_frames:
                    break
                if self.config.real_time:
                    pacer.wait()
        finally:
            primary_exception_active = sys.exc_info()[0] is not None
            cleanup_errors: list[BaseException] = []

            def cleanup(action: Callable[[], object]) -> object | None:
                try:
                    return action()
                except BaseException as exc:
                    cleanup_errors.append(exc)
                    return None

            def close_resource(attribute: str) -> None:
                resource = getattr(self, attribute)
                if resource is None:
                    return
                try:
                    resource.close()
                finally:
                    setattr(self, attribute, None)

            cleanup(lambda: close_resource("glove_receiver"))
            cleanup(lambda: close_resource("pico_receiver"))
            cleanup(lambda: close_resource("springvr_receiver"))
            camera_result = cleanup(self._shutdown_camera)
            if isinstance(camera_result, tuple) and len(camera_result) == 2:
                camera_exitcode, camera_alive = camera_result
            cleanup(self.backend.shutdown)
            dashboard_result = cleanup(self._shutdown_dashboard)
            if isinstance(dashboard_result, tuple) and len(dashboard_result) == 2:
                exitcode, alive = dashboard_result
            for channel in (
                self.queues.snapshots, self.queues.events, self.queues.control,
                self.queues.camera, self.camera_queue,
            ):
                cleanup(channel.close)
                cleanup(channel.cancel_join_thread)
            if cleanup_errors and not primary_exception_active:
                raise cleanup_errors[0]
        return RuntimeResult(
            frames, final_time, self.mapper.profile, False, self.backend.backend_name,
            exitcode, alive, last_decision.command, last_decision.hold,
            last_decision.estopped, last_decision.armed, camera_exitcode, camera_alive,
            self.camera_updates,
            self.camera_landmark_frames, self.camera_command_frames,
        )
