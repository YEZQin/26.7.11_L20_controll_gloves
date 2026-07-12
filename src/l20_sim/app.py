"""Backend-independent simulation playback loop."""

from __future__ import annotations

from dataclasses import dataclass
import math
import time
from typing import Callable

from .backend import HandBackend
from .mapping import L20Mapper
from .protocol import L20Command20
from .recorder import FrameRecord, FrameRecorder
from .sources import MotionSample, MotionSource
from .trajectory import CommandRateLimiter


@dataclass(frozen=True, slots=True)
class RunResult:
    frames: int
    simulation_time: float
    emergency_stopped: bool


@dataclass(frozen=True, slots=True)
class FrameSnapshot:
    playback_time: float
    command20: tuple[float, ...]
    q16_target: dict[str, float]
    q21_target: dict[str, float]
    actual_command20: tuple[float, ...] | None


class SimulationApp:
    def __init__(
        self,
        mapper: L20Mapper,
        source: MotionSource,
        backend: HandBackend,
        *,
        safe_command: L20Command20,
        recorder: FrameRecorder | None = None,
        frame_sink: Callable[[FrameSnapshot], None] | None = None,
        loop: bool = False,
        speed: float = 1.0,
        max_delta_per_second: float = 600.0,
        real_time: bool = True,
    ) -> None:
        self.mapper = mapper
        self.source = source
        self.backend = backend
        self.safe_command = safe_command
        self.recorder = recorder
        self.frame_sink = frame_sink
        self.loop = bool(loop)
        self.speed = min(4.0, max(0.1, float(speed)))
        self.real_time = real_time
        self.paused = False
        self.single_step_requested = False
        self.emergency_stopped = False
        self._estop_pending = False
        self.quit_requested = False
        self.rate_limiter = CommandRateLimiter(max_delta_per_second)

    def handle_key(self, key: str) -> None:
        if key == "space":
            self.paused = not self.paused
        elif key == "." and self.paused:
            self.single_step_requested = True
        elif key.lower() == "l":
            self.loop = not self.loop
        elif key == "+":
            self.speed = min(4.0, round(self.speed + 0.1, 10))
        elif key == "-":
            self.speed = max(0.1, round(self.speed - 0.1, 10))
        elif key.lower() == "e":
            if not self.emergency_stopped:
                self.emergency_stopped = True
                self._estop_pending = True
        elif key.lower() == "q":
            self.quit_requested = True

    def _record(
        self,
        sample: MotionSample,
        command: L20Command20,
        q16_target: dict[str, float],
        q21_target: dict[str, float],
        state,
    ) -> None:
        if self.recorder is None:
            return
        q16_actual = {name: state.positions[name] for name in q16_target if name in state.positions}
        error = {name: target - q16_actual[name] for name, target in q16_target.items() if name in q16_actual}
        tracking_rms_error = (
            math.sqrt(sum(value * value for value in error.values()) / len(error))
            if error
            else 0.0
        )
        max_abs_velocity = max(
            (abs(float(value)) for value in state.velocities.values()), default=0.0
        )
        settled = (
            len(q16_actual) == len(q16_target)
            and tracking_rms_error < 0.02
            and max_abs_velocity < 0.1
        )
        self.recorder.write(
            FrameRecord(
                timestamp=time.time(),
                simulation_time=state.simulation_time,
                source=sample.source,
                gesture_name=sample.gesture_name,
                backend=str(getattr(self.backend, "backend_name", type(self.backend).__name__)),
                command20=list(command.values),
                q16_target=q16_target,
                q21_target=q21_target,
                q16_actual=q16_actual,
                q21_actual=dict(state.positions),
                q21_velocity=dict(state.velocities),
                position_error=error,
                max_abs_velocity=max_abs_velocity,
                tracking_rms_error=tracking_rms_error,
                settled=settled,
                contact_points=state.contacts,
                collision_count=state.collision_count,
                paused=self.paused,
                emergency_stopped=self.emergency_stopped,
            )
        )

    def run(self, *, max_frames: int | None = None) -> RunResult:
        if max_frames is not None and max_frames < 1:
            raise ValueError("max_frames must be positive or None")
        frames = 0
        playback_time = 0.0
        final_simulation_time = 0.0
        self.source.reset()
        self.rate_limiter.reset(self.safe_command)
        last_sample = self.source.sample(0.0, loop=self.loop)
        last_command = self.safe_command
        last_q16_target = self.mapper.to_q16(last_command)
        last_q21_target = self.mapper.expand_mimics(last_q16_target)
        last_playback_time = 0.0
        try:
            self.backend.load()
            if self.recorder is not None:
                self.recorder.open()
            while not self.quit_requested and (max_frames is None or frames < max_frames):
                poll_keys = getattr(self.backend, "poll_keys", lambda: set())
                for key in poll_keys():
                    self.handle_key(key)
                if self._estop_pending:
                    self.backend.hold()
                    measured = self.backend.get_state().positions
                    if all(name in measured for name in last_q16_target):
                        last_q16_target = {
                            name: measured[name] for name in last_q16_target
                        }
                        last_command = self.mapper.to_command20(last_q16_target)
                        last_q21_target = self.mapper.expand_mimics(last_q16_target)
                    self._estop_pending = False
                active = not self.emergency_stopped and (
                    not self.paused or self.single_step_requested
                )
                current_sample: MotionSample | None = None
                current_command: L20Command20 | None = None
                q16_target: dict[str, float] | None = None
                if active:
                    last_playback_time = playback_time
                    current_sample = self.source.sample(playback_time, loop=self.loop)
                    dt = float(getattr(self.backend, "time_step", 1.0 / 240.0))
                    current_command = self.rate_limiter.apply(current_sample.command, dt)
                    q16_target = self.mapper.to_q16(current_command)
                    q21_target = self.mapper.expand_mimics(q16_target)
                    self.backend.command(q21_target)
                    last_sample = current_sample
                    last_command = current_command
                    last_q16_target = q16_target
                    last_q21_target = q21_target
                    playback_time += dt * self.speed
                    self.single_step_requested = False
                if not self.emergency_stopped:
                    self.backend.step()
                state = self.backend.get_state()
                final_simulation_time = state.simulation_time
                if self.frame_sink is not None:
                    q16_actual = {
                        name: state.positions[name]
                        for name in last_q16_target
                        if name in state.positions
                    }
                    actual_command20 = (
                        self.mapper.to_command20(q16_actual).values
                        if len(q16_actual) == len(last_q16_target)
                        else None
                    )
                    self.frame_sink(
                        FrameSnapshot(
                            playback_time=last_playback_time,
                            command20=last_command.values,
                            q16_target=dict(last_q16_target),
                            q21_target=dict(last_q21_target),
                            actual_command20=actual_command20,
                        )
                    )
                self._record(
                    last_sample, last_command, last_q16_target, last_q21_target, state
                )
                status = (
                    f"{'E-STOP' if self.emergency_stopped else 'PAUSED' if self.paused else 'RUN'} | "
                    f"loop={'ON' if self.loop else 'OFF'} | speed={self.speed:.1f}x | "
                    f"gesture={last_sample.gesture_name} | frame={frames + 1}"
                )
                getattr(self.backend, "set_status_text", lambda text: None)(status)
                frames += 1
                if self.real_time:
                    time.sleep(float(getattr(self.backend, "time_step", 1.0 / 240.0)))
        finally:
            if self.recorder is not None:
                self.recorder.close()
            self.backend.shutdown()
        return RunResult(frames, final_simulation_time, self.emergency_stopped)
