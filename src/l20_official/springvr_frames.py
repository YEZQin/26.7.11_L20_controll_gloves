from __future__ import annotations

from dataclasses import dataclass
from enum import Enum

from .protocol import OfficialCommand20
from .springvr_health import SpringVrHealthSnapshot
from .springvr_protocol import SpringVrFrame


class SpringVrAction(str, Enum):
    LAUNCH_CHECK = "springvr_launch_check"
    CHECK_UDP = "springvr_check_udp"
    CAPTURE_OPEN = "springvr_capture_open"
    CAPTURE_FIST = "springvr_capture_fist"
    CAPTURE_SIDE = "springvr_capture_side"
    CAPTURE_OPEN_ZERO = "springvr_capture_open_zero"
    CAPTURE_THUMB_OPPOSITION = "springvr_capture_thumb_opposition"
    RESET_DIRECT_ZERO = "springvr_reset_direct_zero"


@dataclass(frozen=True, slots=True)
class SpringVrJointMetric:
    name: str
    normalized: float
    deadzone: bool
    saturated: bool


@dataclass(frozen=True, slots=True)
class SpringVrPreflight:
    sdk_ok: bool
    usb_ok: bool
    driver: str
    miiglove_running: bool
    launched: bool
    udp_bound: bool
    message: str
    sdk_fingerprint: str


@dataclass(frozen=True, slots=True)
class SpringVrFeedback:
    preflight: SpringVrPreflight
    frame: SpringVrFrame | None
    health: SpringVrHealthSnapshot
    calibration_stage: str
    calibration_ready: bool
    command: OfficialCommand20
    target_q16: tuple[float, ...]
    actual_q16: tuple[float, ...]
    integrity_checks: tuple[tuple[str, bool, str], ...]
    mapping_mode: str = "calibrated"
    mapping_ready: bool = False
    mapping_message: str = ""
    zero_status: str = ""
    zero_message: str = ""
    joint_metrics: tuple[SpringVrJointMetric, ...] = ()
    finger_flexion: tuple[float, ...] = ()
    lateral: tuple[float, ...] = ()
    thumb_alignment_status: str = ""
    thumb_alignment_message: str = ""
