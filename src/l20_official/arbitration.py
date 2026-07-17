"""Single-writer source arbitration and fail-safe teleoperation watchdog."""

from __future__ import annotations

from .frames import ControlDecision, ControlMode, SafetyEvent, SourceFrame
from .protocol import OfficialCommand20


WATCHDOG_MODES = frozenset(
    {
        ControlMode.GLOVE,
        ControlMode.CAMERA,
        ControlMode.ROS2,
        ControlMode.SPRINGVR,
        ControlMode.PICO,
    }
)


class CommandSmoother:
    """Bound raw-command velocity so MuJoCo never receives step discontinuities."""

    def __init__(self, initial: OfficialCommand20, *, max_delta_per_second: float = 600.0) -> None:
        if max_delta_per_second <= 0:
            raise ValueError("max_delta_per_second must be positive")
        self.previous = initial
        self.max_delta_per_second = float(max_delta_per_second)

    def apply(self, target: OfficialCommand20, *, dt: float) -> OfficialCommand20:
        if dt <= 0:
            raise ValueError("smoother dt must be positive")
        maximum = self.max_delta_per_second * dt
        values = []
        for previous, wanted in zip(self.previous.values, target.values, strict=True):
            values.append(previous + min(maximum, max(-maximum, wanted - previous)))
        self.previous = OfficialCommand20.from_values(values)
        return self.previous


class ControlArbiter:
    def __init__(
        self,
        initial_command: OfficialCommand20,
        *,
        watchdog_seconds: float = 0.150,
        rate_hz: float = 30.0,
    ) -> None:
        if watchdog_seconds <= 0 or rate_hz <= 0:
            raise ValueError("watchdog_seconds and rate_hz must be positive")
        self.watchdog_seconds = float(watchdog_seconds)
        self.period = 1.0 / float(rate_hz)
        self.mode = ControlMode.MANUAL
        self.armed = False
        self.hold = False
        self.estopped = False
        self._manual_hold = False
        self.last_command = initial_command
        self.last_frame_at: float | None = None
        self.last_emitted_at: float | None = None
        self.pending = True
        self._last_source_state: dict[str, tuple[int, float]] = {}

    def select_mode(self, mode: ControlMode, *, now: float) -> None:
        self.mode = ControlMode(mode)
        self.armed = False
        self.hold = self._manual_hold or self.mode in {
            ControlMode.SPRINGVR,
            ControlMode.PICO,
        }
        self.last_frame_at = now
        self.pending = True

    def arm(self, *, now: float) -> None:
        if self.estopped:
            raise RuntimeError("cannot arm while emergency stop is active")
        self.armed = True
        self.hold = self._manual_hold
        self.last_frame_at = now

    def handle(self, event: SafetyEvent, *, now: float) -> None:
        event = SafetyEvent(event)
        if event is SafetyEvent.ARM:
            self.arm(now=now)
            return
        if event is SafetyEvent.ESTOP:
            self.estopped = True
            self.armed = False
            self.hold = True
        elif event is SafetyEvent.RESET_ESTOP:
            self.estopped = False
            self.armed = False
            self.hold = True
        elif event is SafetyEvent.HOLD:
            self._manual_hold = True
            self.hold = True
        elif event is SafetyEvent.RESUME:
            self._manual_hold = False
            if (
                not self.estopped
                and (self.mode not in WATCHDOG_MODES or self.armed)
            ):
                self.hold = False
        elif event is SafetyEvent.DISARM:
            self.armed = False
            self.hold = True
        self.last_frame_at = now

    def ingest(self, frame: SourceFrame) -> bool:
        if self.estopped or self.hold or frame.source != self.mode.value:
            return False
        if self.mode in WATCHDOG_MODES and not self.armed:
            return False
        previous = self._last_source_state.get(frame.source)
        if previous is not None and (frame.sequence <= previous[0] or frame.timestamp <= previous[1]):
            return False
        self._last_source_state[frame.source] = (frame.sequence, frame.timestamp)
        self.last_frame_at = frame.timestamp
        self.last_command = frame.command
        self.pending = True
        self.hold = False
        return True

    def tick(self, now: float) -> ControlDecision:
        if (
            not self.estopped
            and self.mode in WATCHDOG_MODES
            and self.armed
            and self.last_frame_at is not None
            and now - self.last_frame_at > self.watchdog_seconds
        ):
            self.armed = False
            self.hold = True
        can_emit = self.last_emitted_at is None or now - self.last_emitted_at + 1e-12 >= self.period
        emit = self.pending and can_emit and not self.estopped and not self.hold
        if emit:
            self.pending = False
            self.last_emitted_at = now
        return ControlDecision(
            command=self.last_command,
            emit=emit,
            hold=self.hold or self.estopped,
            estopped=self.estopped,
            armed=self.armed,
            mode=self.mode,
        )
