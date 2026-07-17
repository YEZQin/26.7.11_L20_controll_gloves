from __future__ import annotations

from collections import deque
import math

from .pico_frames import PicoHealth
from .pico_protocol import PicoHandFrame, SourceEndpoint


class PicoHealthMonitor:
    def __init__(self, stale_seconds: float = 0.150) -> None:
        self._stale_seconds = float(stale_seconds)
        self._receive_times: deque[float] = deque(maxlen=256)
        self._last_sequences: dict[str, int] = {}
        self._last_sequence: int | None = None
        self._last_tracked_at: float | None = None
        self._source: SourceEndpoint | None = None
        self._tracked = False
        self._total = 0
        self._valid = 0
        self._rejected = 0
        self._dropped = 0
        self._out_of_order = 0
        self._last_error = ""

    def accept(self, frame: PicoHandFrame) -> bool:
        if not frame.tracked:
            return self.tracking_lost(frame)
        return self._accept_frame(frame, tracked=True)

    def tracking_lost(self, frame: PicoHandFrame) -> bool:
        if frame.tracked:
            raise ValueError("tracking_lost requires an untracked PICO frame")
        return self._accept_frame(frame, tracked=False)

    def reject(self, reason: str) -> None:
        self._total += 1
        self._rejected += 1
        self._last_error = str(reason)

    def snapshot(self, now: float) -> PicoHealth:
        self._trim_receive_times(now)
        frame_age = (
            None if self._last_tracked_at is None else now - self._last_tracked_at
        )
        stale = frame_age is None or frame_age >= self._stale_seconds or math.isclose(
            frame_age,
            self._stale_seconds,
            rel_tol=1e-12,
            abs_tol=1e-12,
        )
        return PicoHealth(
            total=self._total,
            valid=self._valid,
            rejected=self._rejected,
            dropped=self._dropped,
            out_of_order=self._out_of_order,
            fps=float(len(self._receive_times)),
            frame_age_ms=None if frame_age is None else frame_age * 1000.0,
            stale=stale,
            tracked=self._tracked,
            last_sequence=self._last_sequence,
            last_error=self._last_error,
            source=self._source,
        )

    def _accept_frame(self, frame: PicoHandFrame, *, tracked: bool) -> bool:
        self._total += 1
        previous = self._last_sequences.get(frame.hand)
        if previous is not None:
            delta = (frame.sequence - previous) & 0xFFFFFFFF
            if not 1 <= delta <= 0x7FFFFFFF:
                self._rejected += 1
                self._out_of_order += 1
                self._last_error = "PICO frame sequence is duplicate or out of order"
                return False
            self._dropped += delta - 1

        self._last_sequences[frame.hand] = frame.sequence
        self._last_sequence = frame.sequence
        self._source = frame.source
        self._tracked = tracked
        if tracked:
            self._last_tracked_at = frame.received_at
        self._receive_times.append(frame.received_at)
        self._trim_receive_times(frame.received_at)
        self._valid += 1
        self._last_error = ""
        return True

    def _trim_receive_times(self, now: float) -> None:
        cutoff = now - 1.0
        while self._receive_times and self._receive_times[0] < cutoff:
            self._receive_times.popleft()
