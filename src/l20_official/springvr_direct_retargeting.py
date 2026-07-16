from __future__ import annotations

from dataclasses import dataclass
import math
from statistics import median
from typing import Sequence

from .protocol import OfficialCommand20, OfficialL20Mapper, SDK_URDF_JOINT_TO_SLOT
from .springvr_calibration import canonicalize_quaternion, relative_rotation_vector
from .springvr_frames import SpringVrJointMetric
from .springvr_protocol import Quaternion, SpringVrFrame


IDENTITY: Quaternion = (0.0, 0.0, 0.0, 1.0)
FINGER_NAMES = ("thumb", "index", "middle", "ring", "little")
FLEX_DEADZONE = 0.03
LATERAL_DEADZONE = 0.02
OPEN_ZERO_FRAMES = 30
OPEN_ZERO_MAXIMUM_GAP_SECONDS = 0.150
OPEN_ZERO_MAXIMUM_DEVIATION_RAD = 0.05
THUMB_OPPOSITION_MINIMUM_SPAN_RAD = 0.15
OFFICIAL_OPEN_RAW20 = (
    255, 255, 255, 255, 255,
    255, 10, 100, 180, 240,
    245, 255, 255, 255, 255,
    255, 255, 255, 255, 255,
)


@dataclass(frozen=True, slots=True)
class SpringVrDirectResult:
    command: OfficialCommand20
    joints: tuple[SpringVrJointMetric, ...]
    finger_flexion: tuple[float, float, float, float, float]
    lateral: tuple[float, float, float, float, float]


class SpringVrDirectRetargeter:
    def __init__(
        self,
        hand: str,
        neutral_rotations: Sequence[Sequence[float]] | None = None,
    ) -> None:
        if hand not in {"left", "right"}:
            raise ValueError("hand must be left or right")
        self.hand = hand
        self.mapper = OfficialL20Mapper.for_hand(hand)
        self._sdk_default_rotations = (IDENTITY,) * 48
        self._neutral_rotations = self._validated_rotations(
            neutral_rotations or self._sdk_default_rotations
        )
        self._neutral_source = "sdk_default"
        self._open_q16 = self.mapper.to_q16(
            OfficialCommand20.from_values(OFFICIAL_OPEN_RAW20)
        )
        mirror = 1.0 if hand == "left" else -1.0
        self._default_thumb_opposition_axis = (0.0, 0.0, mirror)
        self._thumb_opposition_axis = self._default_thumb_opposition_axis
        self._thumb_opposition_span = 1.0
        self._thumb_alignment_source = "hand_default"

    @property
    def neutral_rotations(self) -> tuple[Quaternion, ...]:
        return self._neutral_rotations

    @property
    def neutral_source(self) -> str:
        return self._neutral_source

    @property
    def thumb_opposition_axis(self) -> tuple[float, float, float]:
        return self._thumb_opposition_axis

    @property
    def thumb_alignment_source(self) -> str:
        return self._thumb_alignment_source

    def apply_open_zero(self, frames: Sequence[SpringVrFrame]) -> None:
        candidate = self._capture_candidate(frames, label="SpringVR open zero")
        self._neutral_rotations = candidate
        self._neutral_source = "session_open_zero"
        self._reset_thumb_alignment()

    def apply_thumb_opposition(self, frames: Sequence[SpringVrFrame]) -> None:
        if self._neutral_source != "session_open_zero":
            raise ValueError("SpringVR thumb opposition requires session open zero")
        candidate = self._capture_candidate(
            frames, label="SpringVR thumb opposition"
        )
        first_bone = 33 if self.hand == "left" else 18
        vector = relative_rotation_vector(
            self._neutral_rotations[first_bone], candidate[first_bone]
        )
        span = math.sqrt(sum(value * value for value in vector))
        if span < THUMB_OPPOSITION_MINIMUM_SPAN_RAD:
            raise ValueError(
                "SpringVR thumb opposition span must reach at least 0.15 rad"
            )
        axis = tuple(value / span for value in vector)
        self._thumb_opposition_axis = axis  # type: ignore[assignment]
        self._thumb_opposition_span = span
        self._thumb_alignment_source = "session_thumb_opposition"

    def reset_sdk_default(self) -> None:
        self._neutral_rotations = self._sdk_default_rotations
        self._neutral_source = "sdk_default"
        self._reset_thumb_alignment()

    def map(self, frame: SpringVrFrame) -> SpringVrDirectResult:
        if len(frame.rotations) != 48:
            raise ValueError("SpringVR direct mapping requires 48 rotations")
        first_bone = 33 if self.hand == "left" else 18
        mirror = 1.0 if self.hand == "left" else -1.0
        q16: dict[str, float] = dict(self._open_q16)
        requested: dict[str, float] = {}
        deadzones: dict[str, bool] = {}
        finger_flexion: list[float] = []
        lateral: list[float] = []

        for finger_index, finger in enumerate(FINGER_NAMES):
            bones = tuple(first_bone + finger_index * 3 + offset for offset in range(3))
            vectors = tuple(
                relative_rotation_vector(
                    self._neutral_rotations[bone], frame.rotations[bone]
                )
                for bone in bones
            )
            flexions = (
                tuple(max(0.0, abs(vector[0]) - FLEX_DEADZONE) for vector in vectors)
                if finger == "thumb"
                else tuple(
                    max(
                        0.0,
                        math.sqrt(sum(value * value for value in vector))
                        - FLEX_DEADZONE,
                    )
                    for vector in vectors
                )
            )
            finger_flexion.append(
                sum(min(1.0, value / 1.4) for value in flexions) / 3.0
            )
            signed_lateral = mirror * vectors[0][2]
            if abs(signed_lateral) <= LATERAL_DEADZONE:
                signed_lateral = 0.0

            if finger == "thumb":
                axis = self._thumb_opposition_axis
                opposition = sum(
                    value * direction for value, direction in zip(vectors[0], axis)
                )
                orthogonal = tuple(
                    value - opposition * direction
                    for value, direction in zip(vectors[0], axis)
                )
                abduction = mirror * orthogonal[1]
                q16["thumb_joint0"] = self._open_q16["thumb_joint0"] + abduction
                if self._thumb_alignment_source == "session_thumb_opposition":
                    joint = self.mapper.model.independent_revolute["thumb_joint1"]
                    assert joint.upper is not None
                    progress = min(
                        1.0, max(0.0, opposition / self._thumb_opposition_span)
                    )
                    q16["thumb_joint1"] = self._open_q16["thumb_joint1"] + progress * (
                        joint.upper - self._open_q16["thumb_joint1"]
                    )
                else:
                    q16["thumb_joint1"] = self._open_q16["thumb_joint1"] + max(
                        0.0, opposition
                    )
                q16["thumb_joint2"] = self._open_q16["thumb_joint2"] + flexions[0]
                q16["thumb_joint3"] = self._open_q16["thumb_joint3"] + (
                    flexions[1] + flexions[2]
                ) / 2.0
                lateral.append(max(-1.0, min(1.0, opposition / 1.78)))
                deadzones.update(
                    {
                        "thumb_joint0": abs(abduction) <= LATERAL_DEADZONE,
                        "thumb_joint1": abs(opposition) <= LATERAL_DEADZONE,
                        "thumb_joint2": flexions[0] == 0.0,
                        "thumb_joint3": flexions[1] == 0.0 and flexions[2] == 0.0,
                    }
                )
            else:
                q16[f"{finger}_joint0"] = (
                    self._open_q16[f"{finger}_joint0"] + signed_lateral
                )
                q16[f"{finger}_joint1"] = (
                    self._open_q16[f"{finger}_joint1"] + flexions[0]
                )
                q16[f"{finger}_joint2"] = self._open_q16[f"{finger}_joint2"] + (
                    flexions[1] + flexions[2]
                ) / 2.0
                lateral.append(max(-1.0, min(1.0, signed_lateral / 0.26)))
                deadzones.update(
                    {
                        f"{finger}_joint0": signed_lateral == 0.0,
                        f"{finger}_joint1": flexions[0] == 0.0,
                        f"{finger}_joint2": flexions[1] == 0.0 and flexions[2] == 0.0,
                    }
                )

        requested.update(q16)
        command = self.mapper.to_command20(q16)
        mapped_q16 = self.mapper.to_q16(command)
        metrics: list[SpringVrJointMetric] = []
        for name in SDK_URDF_JOINT_TO_SLOT:
            joint = self.mapper.model.independent_revolute[name]
            assert joint.lower is not None and joint.upper is not None
            value = mapped_q16[name]
            normalized = (value - joint.lower) / (joint.upper - joint.lower)
            metrics.append(
                SpringVrJointMetric(
                    name=name,
                    normalized=min(1.0, max(0.0, normalized)),
                    deadzone=deadzones[name],
                    saturated=requested[name] < joint.lower
                    or requested[name] > joint.upper,
                )
            )
        return SpringVrDirectResult(
            command=command,
            joints=tuple(metrics),
            finger_flexion=tuple(finger_flexion),  # type: ignore[arg-type]
            lateral=tuple(lateral),  # type: ignore[arg-type]
        )

    def _reset_thumb_alignment(self) -> None:
        self._thumb_opposition_axis = self._default_thumb_opposition_axis
        self._thumb_opposition_span = 1.0
        self._thumb_alignment_source = "hand_default"

    def _capture_candidate(
        self,
        frames: Sequence[SpringVrFrame],
        *,
        label: str,
    ) -> tuple[Quaternion, ...]:
        captured = tuple(frames)
        if len(captured) < OPEN_ZERO_FRAMES:
            raise ValueError(f"{label} requires at least 30 frames")
        device_id = captured[0].device_id
        coordinate_space = captured[0].coordinate_space
        previous_time: float | None = None
        for frame in captured:
            if frame.device_id != device_id:
                raise ValueError(f"{label} device_id changed")
            if frame.coordinate_space != coordinate_space:
                raise ValueError(f"{label} coordinate_space changed")
            if len(frame.rotations) != 48:
                raise ValueError(f"{label} requires 48 rotations")
            if not math.isfinite(frame.received_at):
                raise ValueError(f"{label} received_at must be finite")
            if previous_time is not None:
                interval = frame.received_at - previous_time
                if interval <= 0.0:
                    raise ValueError(
                        f"{label} received_at must be strictly increasing"
                    )
                if interval >= OPEN_ZERO_MAXIMUM_GAP_SECONDS or math.isclose(
                    interval,
                    OPEN_ZERO_MAXIMUM_GAP_SECONDS,
                    rel_tol=0.0,
                    abs_tol=1e-12,
                ):
                    raise ValueError(f"{label} frame gap reached 150 ms")
            previous_time = frame.received_at
        candidate = tuple(
            _median_quaternion(tuple(frame.rotations[index] for frame in captured))
            for index in range(48)
        )
        first_bone = 33 if self.hand == "left" else 18
        for bone in range(first_bone, first_bone + 15):
            maximum = max(
                math.sqrt(
                    sum(
                        value * value
                        for value in relative_rotation_vector(
                            candidate[bone], frame.rotations[bone]
                        )
                    )
                )
                for frame in captured
            )
            if maximum > OPEN_ZERO_MAXIMUM_DEVIATION_RAD and not math.isclose(
                maximum,
                OPEN_ZERO_MAXIMUM_DEVIATION_RAD,
                rel_tol=0.0,
                abs_tol=1e-12,
            ):
                raise ValueError(
                    f"{label} bone {bone} is not stable: {maximum:.4f} rad"
                )
        return candidate

    @staticmethod
    def _validated_rotations(
        rotations: Sequence[Sequence[float]],
    ) -> tuple[Quaternion, ...]:
        if len(rotations) != 48:
            raise ValueError("SpringVR direct neutral requires 48 rotations")
        result: list[Quaternion] = []
        for index, rotation in enumerate(rotations):
            if len(rotation) != 4:
                raise ValueError(f"SpringVR direct neutral rotation {index} is invalid")
            values = tuple(float(value) for value in rotation)
            if not all(math.isfinite(value) for value in values):
                raise ValueError(f"SpringVR direct neutral rotation {index} is not finite")
            norm = math.sqrt(sum(value * value for value in values))
            if norm <= 1e-12:
                raise ValueError(f"SpringVR direct neutral rotation {index} has zero norm")
            result.append(tuple(value / norm for value in values))  # type: ignore[arg-type]
        return tuple(result)


def _median_quaternion(rotations: Sequence[Quaternion]) -> Quaternion:
    reference = canonicalize_quaternion(rotations[0])
    aligned: list[Quaternion] = []
    for rotation in rotations:
        current = canonicalize_quaternion(rotation)
        if sum(a * b for a, b in zip(reference, current)) < 0.0:
            current = tuple(-value for value in current)  # type: ignore[assignment]
        aligned.append(current)
    return canonicalize_quaternion(
        tuple(median(rotation[index] for rotation in aligned) for index in range(4))
    )
