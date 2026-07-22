"""Qt-free state and reducers for the official L20 control station."""

from __future__ import annotations

from dataclasses import dataclass, replace

from .protocol import OfficialCommand20
from .tactile import TactileFrame


SLOT_LABELS = (
    "0 拇指根部", "1 食指根部", "2 中指根部", "3 无名指根部", "4 小指根部",
    "5 拇指侧摆", "6 食指侧摆", "7 中指侧摆", "8 无名指侧摆", "9 小指侧摆",
    "10 拇指旋转", "11 保留", "12 保留", "13 保留", "14 保留",
    "15 拇指指尖", "16 食指指尖", "17 中指指尖", "18 无名指指尖", "19 小指指尖",
)


@dataclass(frozen=True, slots=True)
class SliderState:
    slot: int
    label: str
    value: float
    enabled: bool


@dataclass(frozen=True, slots=True)
class DashboardState:
    hand: str
    sliders: tuple[SliderState, ...]
    command: OfficialCommand20
    tactile: TactileFrame | None
    tactile_stale: bool
    glove_latency_ms: float | None
    glove_dropped: int
    glove_sequence: int | None
    mapping_profile: str
    armed: bool
    hold: bool
    estopped: bool
    hardware_output_enabled: bool
    input_mode: str

    @classmethod
    def initial(cls, hand: str, *, input_mode: str = "manual") -> "DashboardState":
        if hand not in {"left", "right"}:
            raise ValueError("hand must be left or right")
        if input_mode not in {
            "manual", "glove", "replay", "camera", "ros2", "springvr", "pico"
        }:
            raise ValueError("invalid dashboard input mode")
        command = OfficialCommand20.from_values([255] * 20)
        sliders = tuple(
            SliderState(slot, label, command.values[slot], not 11 <= slot <= 14)
            for slot, label in enumerate(SLOT_LABELS)
        )
        return cls(
            hand, sliders, command, None, True, None, 0, None, "sdk_urdf",
            False, False, False, False, input_mode,
        )


class DashboardReducer:
    def __init__(self, state: DashboardState) -> None:
        self.state = state

    def apply_tactile(self, frame: TactileFrame) -> DashboardState:
        if frame.hand != self.state.hand:
            raise ValueError("tactile frame hand differs from dashboard")
        self.state = replace(self.state, tactile=frame, tactile_stale=False)
        return self.state

    def tick(self, now: float) -> DashboardState:
        stale = self.state.tactile is None or now - self.state.tactile.timestamp > 0.5
        self.state = replace(self.state, tactile_stale=stale)
        return self.state

    def apply_glove_diagnostics(
        self, *, sequence: int, received_at: float, source_timestamp: float
    ) -> DashboardState:
        previous = self.state.glove_sequence
        dropped = self.state.glove_dropped
        if previous is not None and sequence > previous + 1:
            dropped += sequence - previous - 1
        self.state = replace(
            self.state,
            glove_sequence=sequence,
            glove_latency_ms=max(0.0, (received_at - source_timestamp) * 1000.0),
            glove_dropped=dropped,
        )
        return self.state

    def slider_event(self, slot: int, value: float) -> OfficialCommand20:
        if slot < 0 or slot >= 20:
            raise ValueError("slider slot must be 0..19")
        if 11 <= slot <= 14:
            raise ValueError("reserved L20 slots cannot be edited")
        values = list(self.state.command.values)
        values[slot] = value
        command = OfficialCommand20.from_values(values)
        sliders = tuple(
            replace(item, value=command.values[item.slot]) for item in self.state.sliders
        )
        self.state = replace(self.state, command=command, sliders=sliders)
        return command
