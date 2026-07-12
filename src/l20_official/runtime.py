"""MuJoCo, dashboard, glove and tactile orchestration for official L20 control."""

from __future__ import annotations

from dataclasses import dataclass
import multiprocessing
from queue import Empty, Full
import socket
import time
from typing import Any, Callable
from pathlib import Path

import numpy as np

from l20_sim.mujoco_backend import MujocoBackend

from .arbitration import CommandSmoother, ControlArbiter
from .dashboard_model import DashboardState
from .frames import ControlMode, RuntimeSnapshot, SafetyEvent, SourceFrame
from .glove import GloveReplay, GloveRetargeter, UdpGloveReceiver
from .protocol import OfficialCommand20, OfficialL20Mapper
from .tactile import ContactSample, SimulatedTactileSource, TactileFrame, TactileReplay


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

    def __post_init__(self) -> None:
        if self.hand not in {"left", "right"}:
            raise ValueError("hand must be left or right")
        if self.input not in {"manual", "glove", "replay", "ros2"}:
            raise ValueError("input must be manual, glove, replay or ros2")
        if self.tactile not in {"simulated", "replay", "ros2"}:
            raise ValueError("tactile must be simulated, replay or ros2")
        if not 0 <= self.glove_port <= 65535:
            raise ValueError("glove_port must be 0..65535")
        if self.input == "replay" and self.replay_path is None:
            raise ValueError("replay input requires replay_path")
        if self.tactile == "replay" and self.tactile_replay_path is None:
            raise ValueError("replay tactile requires tactile_replay_path")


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


@dataclass(frozen=True, slots=True)
class RuntimeQueues:
    snapshots: Any
    events: Any
    control: Any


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
    ) -> None:
        self.config = config
        self.dashboard_target = dashboard_target
        self.backend = backend or MujocoBackend(config.hand, gui=config.viewer)
        self.mapper = OfficialL20Mapper.for_hand(config.hand)
        self.safe_command = OfficialCommand20.from_values([255] * 20)
        self.arbiter = ControlArbiter(self.safe_command)
        self.smoother = CommandSmoother(self.safe_command, max_delta_per_second=600.0)
        mode = {
            "manual": ControlMode.MANUAL,
            "glove": ControlMode.GLOVE,
            "replay": ControlMode.CSV,
            "ros2": ControlMode.ROS2,
        }[config.input]
        self.arbiter.select_mode(mode, now=0.0)
        if mode in {ControlMode.GLOVE, ControlMode.ROS2}:
            self.arbiter.arm(now=0.0)
        self._context = multiprocessing.get_context("spawn")
        self.queues = RuntimeQueues(
            self._context.Queue(maxsize=1), self._context.Queue(), self._context.Queue(maxsize=1)
        )
        self.dashboard_process: Any | None = None
        self.glove_receiver: UdpGloveReceiver | None = None
        self.glove_retargeter = GloveRetargeter()
        self.sequence = 0
        self.replay = iter(GloveReplay(config.replay_path)) if config.replay_path else None
        self.tactile_replay = iter(TactileReplay(config.tactile_replay_path)) if config.tactile_replay_path else None
        self.last_tactile: TactileFrame | None = None

    def _start_dashboard(self) -> None:
        if not self.config.gui:
            return
        self.dashboard_process = self._context.Process(
            target=self.dashboard_target,
            args=(self.queues, DashboardState.initial(self.config.hand)),
            name="l20-official-dashboard",
        )
        self.dashboard_process.start()

    def _drain_events(self, now: float) -> None:
        while True:
            try:
                event = self.queues.events.get_nowait()
            except Empty:
                return
            self.arbiter.handle(SafetyEvent(event), now=now)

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

    def run(self, *, max_frames: int | None = None) -> RuntimeResult:
        if max_frames is not None and max_frames < 1:
            raise ValueError("max_frames must be positive or None")
        frames = 0
        final_time = 0.0
        last_decision = self.arbiter.tick(0.0)
        self._start_dashboard()
        if self.config.input == "glove":
            self.glove_receiver = UdpGloveReceiver(self.config.glove_host, self.config.glove_port)
        try:
            self.backend.load()
            while max_frames is None or frames < max_frames:
                if self.dashboard_process is not None and not self.dashboard_process.is_alive():
                    break
                keys = self.backend.poll_keys()
                if "q" in keys:
                    break
                if "e" in keys:
                    self.arbiter.handle(SafetyEvent.ESTOP, now=final_time)
                now = float(self.backend.data.time) if self.backend.data is not None else frames * self.backend.time_step
                self._drain_events(now)
                self._drain_manual(now)
                self._poll_glove(now)
                self._poll_replay(now)
                last_decision = self.arbiter.tick(now)
                if last_decision.estopped or last_decision.hold:
                    self.backend.hold()
                else:
                    smooth = self.smoother.apply(
                        last_decision.command, dt=self.backend.time_step
                    )
                    self.backend.command(self.mapper.to_q21(smooth))
                if not last_decision.estopped:
                    self.backend.step()
                state = self.backend.get_state()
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
                    RuntimeSnapshot(final_time, last_decision.command, self.last_tactile),
                )
                frames += 1
                if self.config.real_time:
                    time.sleep(self.backend.time_step)
        finally:
            if self.glove_receiver is not None:
                self.glove_receiver.close()
            self.backend.shutdown()
            exitcode, alive = self._shutdown_dashboard()
            for channel in (self.queues.snapshots, self.queues.events, self.queues.control):
                channel.close()
                channel.cancel_join_thread()
        return RuntimeResult(
            frames, final_time, self.mapper.profile, False, self.backend.backend_name,
            exitcode, alive, last_decision.command, last_decision.hold,
            last_decision.estopped,
        )
