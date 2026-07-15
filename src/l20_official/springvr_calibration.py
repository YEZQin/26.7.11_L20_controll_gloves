from __future__ import annotations

from dataclasses import asdict, dataclass
from enum import Enum
import json
import math
from numbers import Real
from pathlib import Path
from typing import Mapping, Sequence

import numpy as np

from .springvr_protocol import BONE_NAMES, Quaternion, SpringVrFrame


MINIMUM_FRAMES = 20
MINIMUM_SPAN = 0.15
STABILITY_PERCENTILE = 95.0
MAXIMUM_STABLE_ANGLE = 0.05
SIDE_LOW_PERCENTILE = 5.0
SIDE_HIGH_PERCENTILE = 95.0
MAXIMUM_SAMPLE_GAP_SECONDS = 0.150
MAXIMUM_MEDIAN_INTERVAL_SECONDS = 0.050
MAXIMUM_INTERVAL_IQR_RATIO = 0.75


class CalibrationStage(str, Enum):
    OPEN = "open"
    FIST = "fist"
    SIDE = "side"


@dataclass(frozen=True, slots=True)
class ProjectionTerm:
    bone_index: int
    axis: tuple[float, float, float]
    weight: float


@dataclass(frozen=True, slots=True)
class CalibrationChannel:
    slot: int
    terms: tuple[ProjectionTerm, ...]
    minimum: float
    neutral: float
    maximum: float
    raw_minimum: float
    raw_neutral: float
    raw_maximum: float


@dataclass(frozen=True, slots=True)
class SpringVrCalibration:
    version: int
    device_id: int
    hand: str
    coordinate_space: str
    sdk_fingerprint: str
    open_rotations: tuple[tuple[float, float, float, float], ...]
    channels: tuple[CalibrationChannel, ...]
    quality: tuple[float, ...]

    def save(self, path: str | Path) -> None:
        target = Path(path)
        target.parent.mkdir(parents=True, exist_ok=True)
        target.write_text(
            json.dumps(asdict(self), ensure_ascii=False, allow_nan=False, indent=2, sort_keys=True) + "\n",
            encoding="utf-8",
        )

    @classmethod
    def load(cls, path: str | Path) -> "SpringVrCalibration":
        try:
            payload = json.loads(
                Path(path).read_text(encoding="utf-8"),
                parse_constant=lambda value: _reject_json_constant(value),
            )
        except (json.JSONDecodeError, UnicodeError) as exc:
            raise ValueError("calibration JSON is invalid") from exc
        return _calibration_from_json(payload)


def _reject_json_constant(value: str) -> None:
    raise ValueError(f"calibration numbers must be finite, got {value}")


def _finite_number(value: object, name: str) -> float:
    if isinstance(value, bool) or not isinstance(value, Real):
        raise ValueError(f"{name} must be a finite number")
    number = float(value)
    if not math.isfinite(number):
        raise ValueError(f"{name} must be a finite number")
    return number


def _integer(value: object, name: str) -> int:
    number = _finite_number(value, name)
    if not number.is_integer():
        raise ValueError(f"{name} must be an integer")
    return int(number)


def _object(value: object, name: str) -> dict[str, object]:
    if not isinstance(value, dict):
        raise ValueError(f"{name} must be an object")
    return value


def _array(value: object, name: str, *, length: int | None = None) -> list[object]:
    if not isinstance(value, list) or (length is not None and len(value) != length):
        suffix = f" with {length} entries" if length is not None else ""
        raise ValueError(f"{name} must be an array{suffix}")
    return value


def _text(value: object, name: str) -> str:
    if not isinstance(value, str):
        raise ValueError(f"{name} must be a string")
    return value


def _calibration_from_json(value: object) -> SpringVrCalibration:
    payload = _object(value, "calibration")
    required = {
        "version", "device_id", "hand", "coordinate_space", "sdk_fingerprint",
        "open_rotations", "channels", "quality",
    }
    if set(payload) != required:
        raise ValueError("calibration JSON fields are invalid")
    rotations = tuple(
        tuple(_finite_number(component, f"open_rotations[{index}]") for component in _array(item, f"open_rotations[{index}]", length=4))
        for index, item in enumerate(_array(payload["open_rotations"], "open_rotations", length=48))
    )
    channels: list[CalibrationChannel] = []
    for channel_index, item in enumerate(_array(payload["channels"], "channels")):
        raw = _object(item, f"channels[{channel_index}]")
        expected = {"slot", "terms", "minimum", "neutral", "maximum", "raw_minimum", "raw_neutral", "raw_maximum"}
        if set(raw) != expected:
            raise ValueError(f"channels[{channel_index}] fields are invalid")
        terms: list[ProjectionTerm] = []
        for term_index, term_item in enumerate(_array(raw["terms"], f"channels[{channel_index}].terms")):
            term = _object(term_item, f"channels[{channel_index}].terms[{term_index}]")
            if set(term) != {"bone_index", "axis", "weight"}:
                raise ValueError(f"channels[{channel_index}].terms[{term_index}] fields are invalid")
            axis_values = _array(term["axis"], f"channels[{channel_index}].terms[{term_index}].axis", length=3)
            terms.append(ProjectionTerm(
                _integer(term["bone_index"], "bone_index"),
                tuple(_finite_number(component, "axis") for component in axis_values),
                _finite_number(term["weight"], "weight"),
            ))
        channels.append(CalibrationChannel(
            _integer(raw["slot"], "slot"),
            tuple(terms),
            _finite_number(raw["minimum"], "minimum"),
            _finite_number(raw["neutral"], "neutral"),
            _finite_number(raw["maximum"], "maximum"),
            _finite_number(raw["raw_minimum"], "raw_minimum"),
            _finite_number(raw["raw_neutral"], "raw_neutral"),
            _finite_number(raw["raw_maximum"], "raw_maximum"),
        ))
    calibration = SpringVrCalibration(
        _integer(payload["version"], "version"),
        _integer(payload["device_id"], "device_id"),
        _text(payload["hand"], "hand"),
        _text(payload["coordinate_space"], "coordinate_space"),
        _text(payload["sdk_fingerprint"], "sdk_fingerprint"),
        rotations,
        tuple(channels),
        tuple(_finite_number(item, "quality") for item in _array(payload["quality"], "quality")),
    )
    _validate_calibration(calibration)
    return calibration


def canonicalize_quaternion(q: Sequence[Real]) -> Quaternion:
    if len(q) != 4:
        raise ValueError("quaternion requires four components")
    values = tuple(_finite_number(value, "quaternion component") for value in q)
    norm = math.sqrt(sum(value * value for value in values))
    if norm <= 1e-12:
        raise ValueError("quaternion norm must be positive")
    normalized = tuple(value / norm for value in values)
    if normalized[3] < 0.0 or (
        normalized[3] == 0.0 and next((value for value in normalized[:3] if value != 0.0), 0.0) < 0.0
    ):
        normalized = tuple(-value for value in normalized)
    return normalized


def quat_conjugate(q: Sequence[Real]) -> Quaternion:
    x, y, z, w = canonicalize_quaternion(q)
    return (-x, -y, -z, w)


def quat_multiply(left: Sequence[Real], right: Sequence[Real]) -> Quaternion:
    lx, ly, lz, lw = canonicalize_quaternion(left)
    rx, ry, rz, rw = canonicalize_quaternion(right)
    return canonicalize_quaternion((
        lw * rx + lx * rw + ly * rz - lz * ry,
        lw * ry - lx * rz + ly * rw + lz * rx,
        lw * rz + lx * ry - ly * rx + lz * rw,
        lw * rw - lx * rx - ly * ry - lz * rz,
    ))


def quat_log(q: Sequence[Real]) -> tuple[float, float, float]:
    x, y, z, w = canonicalize_quaternion(q)
    sine = math.sqrt(x * x + y * y + z * z)
    if sine <= 1e-12:
        return (0.0, 0.0, 0.0)
    angle = 2.0 * math.atan2(sine, w)
    scale = angle / sine
    return (x * scale, y * scale, z * scale)


def relative_rotation_vector(open_rotation: Sequence[Real], current_rotation: Sequence[Real]) -> tuple[float, float, float]:
    return quat_log(quat_multiply(quat_conjugate(open_rotation), current_rotation))


def _median_quaternion(rotations: Sequence[Quaternion]) -> Quaternion:
    reference = canonicalize_quaternion(rotations[0])
    aligned = []
    for rotation in rotations:
        current = canonicalize_quaternion(rotation)
        if sum(a * b for a, b in zip(reference, current)) < 0.0:
            current = tuple(-value for value in current)
        aligned.append(current)
    return canonicalize_quaternion(tuple(float(value) for value in np.median(np.asarray(aligned), axis=0)))


def _normalize_vector(vector: Sequence[Real], name: str) -> tuple[float, float, float]:
    values = tuple(_finite_number(value, name) for value in vector)
    norm = math.sqrt(sum(value * value for value in values))
    if norm <= 1e-12:
        raise ValueError(f"{name} span is insufficient")
    result = tuple(value / norm for value in values)
    pivot = max(range(3), key=lambda index: abs(result[index]))
    if result[pivot] < 0.0:
        result = tuple(-value for value in result)
    return result


def _projection(vector: Sequence[Real], axis: Sequence[Real]) -> float:
    return float(sum(value * component for value, component in zip(vector, axis)))


def _percentile_span(values: Sequence[float]) -> tuple[float, float]:
    low, high = np.percentile(
        np.asarray(values, dtype=float),
        (SIDE_LOW_PERCENTILE, SIDE_HIGH_PERCENTILE),
    )
    return float(low), float(high)


def _span_is_insufficient(span: float) -> bool:
    return span < MINIMUM_SPAN and not math.isclose(
        span, MINIMUM_SPAN, rel_tol=0.0, abs_tol=1e-12
    )


class SpringVrCalibrationSession:
    def __init__(self, hand: str, presets: Mapping[str, Sequence[Real]]) -> None:
        if hand not in {"left", "right"}:
            raise ValueError("hand must be left or right")
        self.hand = hand
        self._official_open = self._preset(presets, "张开")
        self._official_fist = self._preset(presets, "握拳")
        self._frames: dict[CalibrationStage, tuple[SpringVrFrame, ...]] = {}
        self._sample_device_id: int | None = None
        self._sample_coordinate_space: str | None = None

    @staticmethod
    def _preset(presets: Mapping[str, Sequence[Real]], name: str) -> tuple[float, ...]:
        if name not in presets:
            raise ValueError(f"official preset {name!r} is missing")
        values = presets[name]
        if len(values) != 20:
            raise ValueError(f"official preset {name!r} must contain 20 values")
        return tuple(_finite_number(value, f"official preset {name!r}") for value in values)

    @property
    def _finger_bones(self) -> tuple[int, ...]:
        start = 18 if self.hand == "right" else 33
        return tuple(range(start, start + 15))

    @property
    def _proximal_bones(self) -> tuple[int, ...]:
        return self._finger_bones[::3]

    def capture(self, stage: CalibrationStage, frames: Sequence[SpringVrFrame]) -> None:
        stage = CalibrationStage(stage)
        captured = tuple(frames)
        if len(captured) < MINIMUM_FRAMES:
            raise ValueError(f"{stage.value} calibration requires at least {MINIMUM_FRAMES} frames")
        if any(len(frame.rotations) != 48 for frame in captured):
            raise ValueError("calibration frames must contain 48 rotations")
        self._validate_timing(captured)
        sample_device_id, sample_coordinate_space = self._validate_sample_identity(captured)
        if stage is CalibrationStage.OPEN:
            self._validate_stability(stage, captured)
        elif stage is CalibrationStage.FIST:
            self._require(CalibrationStage.OPEN)
            self._validate_stability(stage, captured)
            self._flex_axes(captured)
        else:
            self._require(CalibrationStage.OPEN)
            self._require(CalibrationStage.FIST)
            self._side_axes(captured)
        if self._sample_device_id is None:
            self._sample_device_id = sample_device_id
            self._sample_coordinate_space = sample_coordinate_space
        self._frames[stage] = captured

    @staticmethod
    def _validate_timing(frames: Sequence[SpringVrFrame]) -> None:
        times = np.asarray([frame.received_at for frame in frames], dtype=float)
        if not np.all(np.isfinite(times)):
            raise ValueError("calibration received_at values must be finite")
        intervals = np.diff(times)
        if np.any(intervals <= 0.0):
            raise ValueError("calibration received_at values must be strictly increasing")
        maximum = float(np.max(intervals))
        if maximum > MAXIMUM_SAMPLE_GAP_SECONDS and not math.isclose(
            maximum, MAXIMUM_SAMPLE_GAP_SECONDS, rel_tol=0.0, abs_tol=1e-12
        ):
            raise ValueError("calibration frame gap exceeds 150 ms")
        median = float(np.median(intervals))
        if median > MAXIMUM_MEDIAN_INTERVAL_SECONDS:
            raise ValueError("calibration stable frame rate is below 20 Hz")
        lower, upper = np.percentile(intervals, (25.0, 75.0))
        if float(upper - lower) / median > MAXIMUM_INTERVAL_IQR_RATIO:
            raise ValueError("calibration frame interval jitter is too severe")

    def _validate_sample_identity(self, frames: Sequence[SpringVrFrame]) -> tuple[int, str]:
        device_id = self._sample_device_id if self._sample_device_id is not None else frames[0].device_id
        coordinate_space = (
            self._sample_coordinate_space
            if self._sample_coordinate_space is not None
            else frames[0].coordinate_space
        )
        if any(frame.device_id != device_id for frame in frames):
            raise ValueError("calibration frame device_id does not match session samples")
        if any(frame.coordinate_space != coordinate_space for frame in frames):
            raise ValueError("calibration frame coordinate_space does not match session samples")
        return device_id, coordinate_space

    def _require(self, stage: CalibrationStage) -> tuple[SpringVrFrame, ...]:
        try:
            return self._frames[stage]
        except KeyError as exc:
            raise ValueError(f"{stage.value} calibration must be captured first") from exc

    def _open_rotations(self) -> tuple[Quaternion, ...]:
        frames = self._require(CalibrationStage.OPEN)
        return tuple(_median_quaternion([frame.rotations[bone] for frame in frames]) for bone in range(48))

    def _validate_stability(self, stage: CalibrationStage, frames: Sequence[SpringVrFrame]) -> None:
        for bone in self._finger_bones:
            median = _median_quaternion([frame.rotations[bone] for frame in frames])
            angles = [math.sqrt(sum(value * value for value in relative_rotation_vector(median, frame.rotations[bone]))) for frame in frames]
            deviation = float(np.percentile(angles, STABILITY_PERCENTILE))
            if deviation > MAXIMUM_STABLE_ANGLE and not math.isclose(
                deviation, MAXIMUM_STABLE_ANGLE, rel_tol=0.0, abs_tol=1e-12
            ):
                raise ValueError(
                    f"{stage.value} bone {bone} samples are unstable ({BONE_NAMES[bone]})"
                )

    def _flex_axes(self, frames: Sequence[SpringVrFrame] | None = None) -> dict[int, tuple[tuple[float, float, float], float]]:
        fist_frames = tuple(frames) if frames is not None else self._require(CalibrationStage.FIST)
        open_rotations = self._open_rotations()
        axes: dict[int, tuple[tuple[float, float, float], float]] = {}
        for bone in self._finger_bones:
            vectors = [relative_rotation_vector(open_rotations[bone], frame.rotations[bone]) for frame in fist_frames]
            median = tuple(float(value) for value in np.median(np.asarray(vectors), axis=0))
            span = math.sqrt(sum(value * value for value in median))
            if _span_is_insufficient(span):
                raise ValueError(
                    f"bone {bone} flex span {span:.3f} is below 0.15 rad "
                    f"({BONE_NAMES[bone]})"
                )
            axes[bone] = (tuple(value / span for value in median), span)
        return axes

    def _side_axes(self, frames: Sequence[SpringVrFrame] | None = None) -> dict[int, tuple[tuple[float, float, float], ...]]:
        side_frames = tuple(frames) if frames is not None else self._require(CalibrationStage.SIDE)
        open_rotations = self._open_rotations()
        flex_axes = self._flex_axes()
        learned: dict[int, tuple[tuple[float, float, float], ...]] = {}
        for finger, bone in enumerate(self._proximal_bones):
            flex_axis = flex_axes[bone][0]
            residuals = []
            for frame in side_frames:
                vector = relative_rotation_vector(open_rotations[bone], frame.rotations[bone])
                along_flex = _projection(vector, flex_axis)
                residuals.append(tuple(value - along_flex * axis for value, axis in zip(vector, flex_axis)))
            samples = np.asarray(residuals, dtype=float)
            centered = samples - np.mean(samples, axis=0)
            eigenvalues, eigenvectors = np.linalg.eigh(centered.T @ centered / len(centered))
            ordered = list(reversed(np.argsort(eigenvalues)))
            count = 2 if finger == 0 else 1
            axes: list[tuple[float, float, float]] = []
            for component in range(count):
                axis = _normalize_vector(eigenvectors[:, ordered[component]], "side axis")
                low, high = _percentile_span([_projection(sample, axis) for sample in residuals])
                if _span_is_insufficient(high - low):
                    if finger == 0 and component == 1:
                        raise ValueError(
                            "thumb opposition/slot10 span insufficient "
                            f"({BONE_NAMES[bone]})"
                        )
                    raise ValueError(
                        f"bone {bone} side span insufficient ({BONE_NAMES[bone]})"
                    )
                axes.append(axis)
            learned[bone] = tuple(axes)
        return learned

    def finish(self, *, device_id: int, coordinate_space: str, sdk_fingerprint: str) -> SpringVrCalibration:
        for stage in CalibrationStage:
            self._require(stage)
        if isinstance(device_id, bool) or not isinstance(device_id, int) or not 1 <= device_id <= 12:
            raise ValueError("device_id must be an integer in 1..12")
        if coordinate_space not in {"local", "world"}:
            raise ValueError("coordinate_space must be local or world")
        if not isinstance(sdk_fingerprint, str) or not sdk_fingerprint:
            raise ValueError("sdk_fingerprint must be a non-empty string")
        if device_id != self._sample_device_id:
            raise ValueError("finish device_id does not match captured samples")
        if coordinate_space != self._sample_coordinate_space:
            raise ValueError("finish coordinate_space does not match captured samples")

        open_rotations = self._open_rotations()
        flex_axes = self._flex_axes()
        side_axes = self._side_axes()
        side_frames = self._require(CalibrationStage.SIDE)
        channels: list[CalibrationChannel] = []
        quality: list[float] = []

        for finger, proximal in enumerate(self._proximal_bones):
            axis, flex_span = flex_axes[proximal]
            channels.append(CalibrationChannel(
                finger,
                (ProjectionTerm(proximal, axis, 1.0),),
                0.0, 0.0, flex_span,
                self._official_open[finger], self._official_open[finger], self._official_fist[finger],
            ))
            quality.append(flex_span)

        side_slots = (5, 6, 7, 8, 9)
        for slot, proximal in zip(side_slots, self._proximal_bones):
            axis = side_axes[proximal][0]
            values = [_projection(relative_rotation_vector(open_rotations[proximal], frame.rotations[proximal]), axis) for frame in side_frames]
            low, high = _percentile_span(values)
            channels.append(CalibrationChannel(
                slot, (ProjectionTerm(proximal, axis, 1.0),),
                low, 0.0, high, 0.0, self._official_open[slot], 255.0,
            ))
            quality.append(high - low)

        thumb = self._proximal_bones[0]
        opposition_axis = side_axes[thumb][1]
        opposition_values = [_projection(relative_rotation_vector(open_rotations[thumb], frame.rotations[thumb]), opposition_axis) for frame in side_frames]
        opposition_low, opposition_high = _percentile_span(opposition_values)
        channels.append(CalibrationChannel(
            10, (ProjectionTerm(thumb, opposition_axis, 1.0),),
            opposition_low, 0.0, opposition_high, 0.0, self._official_open[10], 255.0,
        ))
        quality.append(opposition_high - opposition_low)

        for finger, proximal in enumerate(self._proximal_bones):
            middle, distal = proximal + 1, proximal + 2
            middle_axis, middle_span = flex_axes[middle]
            distal_axis, distal_span = flex_axes[distal]
            span = 0.5 * (middle_span + distal_span)
            slot = 15 + finger
            channels.append(CalibrationChannel(
                slot,
                (ProjectionTerm(middle, middle_axis, 0.5), ProjectionTerm(distal, distal_axis, 0.5)),
                0.0, 0.0, span,
                self._official_open[slot], self._official_open[slot], self._official_fist[slot],
            ))
            quality.append(span)

        calibration = SpringVrCalibration(
            1, device_id, self.hand, coordinate_space, sdk_fingerprint,
            open_rotations, tuple(sorted(channels, key=lambda channel: channel.slot)), tuple(quality),
        )
        _validate_calibration(calibration)
        return calibration


def _validate_calibration(calibration: SpringVrCalibration) -> None:
    if calibration.version != 1:
        raise ValueError("unsupported calibration version")
    if not 1 <= calibration.device_id <= 12:
        raise ValueError("calibration device_id must be 1..12")
    if calibration.hand not in {"left", "right"}:
        raise ValueError("calibration hand must be left or right")
    if calibration.coordinate_space not in {"local", "world"}:
        raise ValueError("calibration coordinate_space must be local or world")
    if not calibration.sdk_fingerprint:
        raise ValueError("calibration sdk_fingerprint must be non-empty")
    if len(calibration.open_rotations) != 48:
        raise ValueError("calibration requires 48 open rotations")
    expected_slots = (0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 15, 16, 17, 18, 19)
    if tuple(channel.slot for channel in calibration.channels) != expected_slots:
        raise ValueError("calibration channel slots are invalid")
    for rotation in calibration.open_rotations:
        canonicalize_quaternion(rotation)
    for channel in calibration.channels:
        if not channel.terms:
            raise ValueError(f"slot {channel.slot} requires projection terms")
        if not channel.minimum <= channel.neutral <= channel.maximum:
            raise ValueError(f"slot {channel.slot} calibration range is invalid")
        for term in channel.terms:
            if not 0 <= term.bone_index < 48:
                raise ValueError("projection bone_index is invalid")
            _normalize_vector(term.axis, "projection axis")
            _finite_number(term.weight, "projection weight")
        for value in (channel.minimum, channel.neutral, channel.maximum, channel.raw_minimum, channel.raw_neutral, channel.raw_maximum):
            _finite_number(value, f"slot {channel.slot} value")
    for value in calibration.quality:
        _finite_number(value, "quality")
