from __future__ import annotations

from collections import deque
from dataclasses import dataclass
import math

from .springvr_protocol import SpringVrFrame, hand_bone_indices


MOTION_CONFIRMATION_FRAMES = 3
MAX_SELECTED_ANGULAR_VELOCITY_RAD_S = 20.0


@dataclass(frozen=True, slots=True)
class SpringVrHealthSnapshot:
    fps: float
    frame_age_ms: float | None
    total: int
    valid: int
    rejected: int
    dropped: int
    out_of_order: int
    stale: bool
    complete: bool
    last_counter: int | None
    motion_ranges: tuple[float, ...]
    last_error: str
    quaternion_errors: int = 0
    motion_confirmed: tuple[bool, ...] = ()


def _angular_distance(
    first: tuple[float, float, float, float],
    second: tuple[float, float, float, float],
) -> float:
    dot = abs(sum(a * b for a, b in zip(first, second)))
    return 2.0 * math.acos(min(1.0, dot))


class SpringVrIntegrityMonitor:
    def __init__(
        self,
        hand: str,
        *,
        stale_after: float = 0.15,
        motion_threshold: float = 0.02,
    ) -> None:
        self._selected_bones = hand_bone_indices(hand)
        self._stale_after = stale_after
        self._motion_threshold = motion_threshold
        self._receive_times: deque[float] = deque()
        self._motion_ranges = [0.0] * 48
        self._reference_rotations: tuple[
            tuple[float, float, float, float], ...
        ] | None = None
        self._previous_rotations: tuple[
            tuple[float, float, float, float], ...
        ] | None = None
        self._motion_streaks = [0] * 48
        self._motion_confirmed = [False] * 48
        self._last_received_at: float | None = None
        self._last_counter: int | None = None
        self._total = 0
        self._valid = 0
        self._rejected = 0
        self._dropped = 0
        self._out_of_order = 0
        self._last_error = ""
        self._quaternion_errors = 0

    def accept(self, frame: SpringVrFrame) -> bool:
        self._total += 1
        if not math.isfinite(frame.received_at):
            return self._reject_candidate("SpringVR received_at must be finite")
        if self._last_received_at is not None:
            if frame.received_at <= self._last_received_at:
                return self._reject_candidate(
                    "SpringVR received_at must be strictly increasing"
                )
            elapsed = frame.received_at - self._last_received_at
            assert self._previous_rotations is not None
            for index in self._selected_bones:
                speed = _angular_distance(
                    self._previous_rotations[index], frame.rotations[index]
                ) / elapsed
                if (
                    speed > MAX_SELECTED_ANGULAR_VELOCITY_RAD_S
                    and not math.isclose(
                        speed,
                        MAX_SELECTED_ANGULAR_VELOCITY_RAD_S,
                        rel_tol=1e-12,
                        abs_tol=1e-12,
                    )
                ):
                    return self._reject_candidate(
                        f"SpringVR bone {index} angular velocity {speed:.3f} rad/s "
                        f"exceeds {MAX_SELECTED_ANGULAR_VELOCITY_RAD_S:.1f} rad/s"
                    )
        if self._last_counter is not None:
            delta = (frame.counter - self._last_counter) & 0xFFFFFFFF
            if not 1 <= delta <= 0x7FFFFFFF:
                self._rejected += 1
                self._out_of_order += 1
                self._last_error = "SpringVR frame counter is out of order"
                return False
            self._dropped += delta - 1

        if self._reference_rotations is None:
            self._reference_rotations = frame.rotations
        else:
            for index, (reference, current) in enumerate(
                zip(self._reference_rotations, frame.rotations)
            ):
                motion = _angular_distance(reference, current)
                self._motion_ranges[index] = max(self._motion_ranges[index], motion)
                if motion >= self._motion_threshold:
                    self._motion_streaks[index] += 1
                    if self._motion_streaks[index] >= MOTION_CONFIRMATION_FRAMES:
                        self._motion_confirmed[index] = True
                else:
                    self._motion_streaks[index] = 0

        self._last_received_at = frame.received_at
        self._previous_rotations = frame.rotations
        self._last_counter = frame.counter
        self._receive_times.append(frame.received_at)
        self._trim_receive_times(frame.received_at)
        self._valid += 1
        self._last_error = ""
        return True

    def _reject_candidate(self, reason: str) -> bool:
        self._rejected += 1
        self._last_error = reason
        return False

    def reject(self, reason: str, *, category: str = "generic") -> None:
        self._total += 1
        self._rejected += 1
        if category == "quaternion":
            self._quaternion_errors += 1
        self._last_error = reason

    def reset_session(self) -> None:
        """Forget stream-local continuity after a confirmed stale boundary.

        Lifetime totals and observed motion ranges remain available for diagnostics,
        while FPS, counter, reference pose and motion confirmation start from the
        new Miiglove stream session.
        """
        self._receive_times.clear()
        self._reference_rotations = None
        self._previous_rotations = None
        self._motion_streaks = [0] * 48
        self._motion_confirmed = [False] * 48
        self._last_received_at = None
        self._last_counter = None
        self._last_error = ""

    def snapshot(self, now: float) -> SpringVrHealthSnapshot:
        self._trim_receive_times(now)
        frame_age_ms = (
            None
            if self._last_received_at is None
            else (now - self._last_received_at) * 1000.0
        )
        frame_age = (
            None if self._last_received_at is None else now - self._last_received_at
        )
        stale = frame_age is None or frame_age >= self._stale_after or math.isclose(
            frame_age, self._stale_after, rel_tol=1e-12, abs_tol=1e-12
        )
        complete = all(
            self._motion_confirmed[index]
            for index in self._selected_bones
        )
        return SpringVrHealthSnapshot(
            fps=float(len(self._receive_times)),
            frame_age_ms=frame_age_ms,
            total=self._total,
            valid=self._valid,
            rejected=self._rejected,
            dropped=self._dropped,
            out_of_order=self._out_of_order,
            stale=stale,
            complete=complete,
            last_counter=self._last_counter,
            motion_ranges=tuple(self._motion_ranges),
            last_error=self._last_error,
            quaternion_errors=self._quaternion_errors,
            motion_confirmed=tuple(self._motion_confirmed),
        )

    def _trim_receive_times(self, now: float) -> None:
        cutoff = now - 1.0
        while self._receive_times and self._receive_times[0] < cutoff:
            self._receive_times.popleft()
