"""Palm-local human vectors aligned to the official L20 URDF geometry."""

from __future__ import annotations

from dataclasses import dataclass
import json
from pathlib import Path
from typing import Any, Literal, Sequence

import numpy as np


Hand = Literal["left", "right"]
_HAND_NORMAL_SIGN = {"right": 1.0, "left": -1.0}
_PINNED_DEX_COMMIT = "3f56141bc8bd2760d5e452e382937269554ebb21"
_PINNED_VIDEO_SHA256 = "d306af128862940fc6e3c737a42ec6b00a137fff1c37b10805fe2c143c62ddb8"
_OPEN_DIRECTION_DEADBAND_RADIANS = np.deg2rad(15.0)


def _frozen_array(value: object, shape: tuple[int, ...], label: str) -> np.ndarray:
    array = np.asarray(value, dtype=float)
    if array.shape != shape or not np.isfinite(array).all():
        dimensions = "x".join(str(item) for item in shape)
        raise ValueError(f"{label} must be finite {dimensions}")
    copied = np.array(array, dtype=float, copy=True, order="C")
    copied.setflags(write=False)
    return copied


def _unit(vector: np.ndarray, *, label: str) -> np.ndarray:
    length = float(np.linalg.norm(vector))
    if not np.isfinite(length) or length <= 1e-9:
        raise ValueError(f"degenerate {label}")
    return vector / length


@dataclass(frozen=True, slots=True)
class RobotVectorGeometry:
    """Zero-pose palm basis and configured vector lengths in the robot base."""

    palm_basis: np.ndarray
    vector_lengths: np.ndarray
    neutral_directions: np.ndarray

    def __post_init__(self) -> None:
        basis = _frozen_array(self.palm_basis, (3, 3), "palm basis")
        lengths = _frozen_array(self.vector_lengths, (10,), "vector lengths")
        directions = _frozen_array(
            self.neutral_directions, (10, 3), "neutral directions"
        )
        if not np.allclose(basis @ basis.T, np.eye(3), atol=1e-6):
            raise ValueError("palm basis must be orthonormal")
        if not np.isclose(abs(float(np.linalg.det(basis))), 1.0, atol=1e-6):
            raise ValueError("palm basis must be orthonormal")
        if np.any(lengths <= 0.0):
            raise ValueError("vector lengths must be positive")
        if not np.allclose(np.linalg.norm(directions, axis=1), 1.0, atol=1e-6):
            raise ValueError("neutral directions must contain ten unit vectors")
        object.__setattr__(self, "palm_basis", basis)
        object.__setattr__(self, "vector_lengths", lengths)
        object.__setattr__(self, "neutral_directions", directions)


def _palm_basis(points: np.ndarray, hand: Hand) -> np.ndarray:
    if hand not in _HAND_NORMAL_SIGN:
        raise ValueError("hand must be left or right")
    forward = _unit(points[9] - points[0], label="palm")
    lateral_raw = points[5] - points[17]
    lateral = _unit(
        lateral_raw - float(np.dot(lateral_raw, forward)) * forward,
        label="palm",
    )
    normal = (
        _unit(np.cross(lateral, forward), label="palm")
        * _HAND_NORMAL_SIGN[hand]
    )
    return np.stack((lateral, normal, forward))


def palm_local_vector_directions(
    landmarks: object,
    human_indices: object,
    hand: Hand,
) -> np.ndarray:
    """Return ten scale- and camera-pose-independent unit directions."""
    points = np.asarray(landmarks, dtype=float)
    if points.shape != (21, 3) or not np.isfinite(points).all():
        raise ValueError("landmarks must be finite 21x3")
    raw_indices = np.asarray(human_indices)
    if raw_indices.shape != (2, 10) or raw_indices.dtype.kind not in "iu":
        raise ValueError("human indices must be integer 2x10")
    indices = raw_indices.astype(np.intp, copy=False)
    if indices.min() < 0 or indices.max() >= len(points):
        raise ValueError("human indices exceed the 21 landmarks")

    human_basis = _palm_basis(points, hand)
    world_vectors = points[indices[1]] - points[indices[0]]
    lengths = np.linalg.norm(world_vectors, axis=1)
    if not np.isfinite(lengths).all() or np.any(lengths <= 1e-9):
        raise ValueError("degenerate target vector")
    return np.ascontiguousarray(
        (world_vectors @ human_basis.T) / lengths[:, None], dtype=float
    )


def _unit_directions(value: object, *, label: str) -> np.ndarray:
    directions = np.asarray(value, dtype=float)
    if directions.shape != (10, 3) or not np.isfinite(directions).all():
        raise ValueError(f"{label} must be finite 10x3")
    if not np.allclose(np.linalg.norm(directions, axis=1), 1.0, atol=1e-6):
        raise ValueError(f"{label} must contain ten unit vectors")
    return directions


def _row_rotation_from_to(source: np.ndarray, target: np.ndarray) -> np.ndarray:
    """Return a proper rotation R for row vectors such that source @ R == target."""
    cosine = float(np.clip(np.dot(source, target), -1.0, 1.0))
    cross = np.cross(source, target)
    sine = float(np.linalg.norm(cross))
    if sine <= 1e-10:
        if cosine > 0.0:
            return np.eye(3)
        candidate = np.eye(3)[int(np.argmin(np.abs(source)))]
        axis = _unit(np.cross(source, candidate), label="neutral direction")
        return 2.0 * np.outer(axis, axis) - np.eye(3)
    skew = np.asarray(
        (
            (0.0, -cross[2], cross[1]),
            (cross[2], 0.0, -cross[0]),
            (-cross[1], cross[0], 0.0),
        )
    )
    column_rotation = np.eye(3) + skew + skew @ skew * ((1.0 - cosine) / sine**2)
    return column_rotation.T


def _direction_after_open_deadband(
    current: np.ndarray, neutral: np.ndarray
) -> np.ndarray:
    """Remove small anatomical/camera direction offsets around an open hand."""
    cosine = float(np.clip(np.dot(neutral, current), -1.0, 1.0))
    angle = float(np.arccos(cosine))
    if angle <= _OPEN_DIRECTION_DEADBAND_RADIANS:
        return neutral
    if np.isclose(angle, np.pi, atol=1e-8):
        return current
    residual = angle - _OPEN_DIRECTION_DEADBAND_RADIANS
    fraction = residual / angle
    sine = float(np.sin(angle))
    adjusted = (
        np.sin((1.0 - fraction) * angle) / sine * neutral
        + np.sin(fraction * angle) / sine * current
    )
    return _unit(adjusted, label="deadband direction")


def aligned_vector_reference(
    landmarks: object,
    human_indices: object,
    geometry: RobotVectorGeometry,
    hand: Hand,
    *,
    human_neutral_directions: object | None = None,
) -> np.ndarray:
    """Return ten human-relative vectors aligned to the robot's neutral geometry."""
    local_directions = palm_local_vector_directions(landmarks, human_indices, hand)
    if human_neutral_directions is not None:
        human_neutral = _unit_directions(
            human_neutral_directions, label="human neutral directions"
        )
        local_directions = np.stack(
            [
                _direction_after_open_deadband(current, human_open)
                @ _row_rotation_from_to(human_open, robot_open)
                for current, human_open, robot_open in zip(
                    local_directions,
                    human_neutral,
                    geometry.neutral_directions,
                    strict=True,
                )
            ]
        )
    reference = (local_directions * geometry.vector_lengths[:, None]) @ geometry.palm_basis
    if reference.shape != (10, 3) or not np.isfinite(reference).all():
        raise ValueError("aligned reference must be finite 10x3")
    return np.ascontiguousarray(reference, dtype=np.float32)


def load_human_neutral_directions(project_root: Path) -> np.ndarray:
    """Load the pinned official-video open-hand directions with provenance checks."""
    path = Path(project_root) / "config" / "l20_human_neutral.json"
    payload = json.loads(path.read_text(encoding="utf-8"))
    source = payload.get("source", {})
    if (
        source.get("commit") != _PINNED_DEX_COMMIT
        or source.get("video_sha256") != _PINNED_VIDEO_SHA256
        or source.get("frames") != [551, 570]
        or source.get("hand") != "left"
    ):
        raise ValueError("human neutral direction provenance is invalid")
    directions = _unit_directions(
        payload.get("palm_local_unit_directions"), label="human neutral directions"
    )
    frozen = np.array(directions, dtype=float, copy=True, order="C")
    frozen.setflags(write=False)
    return frozen


def measure_robot_geometry(
    retargeting: Any,
    origin_names: Sequence[str],
    task_names: Sequence[str],
    hand: Hand,
) -> RobotVectorGeometry:
    """Measure the selected official L20 URDF at its zero pose."""
    if hand not in _HAND_NORMAL_SIGN:
        raise ValueError("hand must be left or right")
    if len(origin_names) != 10 or len(task_names) != 10:
        raise ValueError("retarget config requires ten origin/task link pairs")
    robot = retargeting.optimizer.robot
    if callable(getattr(retargeting, "get_qpos", None)):
        neutral_qpos = np.asarray(retargeting.get_qpos(), dtype=float)
    else:
        neutral_qpos = np.asarray(robot.q0, dtype=float)
    if (
        neutral_qpos.shape != np.asarray(robot.q0).shape
        or not np.isfinite(neutral_qpos).all()
    ):
        raise ValueError("robot neutral qpos must match the URDF degrees of freedom")
    robot.compute_forward_kinematics(neutral_qpos)

    def position(name: str) -> np.ndarray:
        pose = np.asarray(robot.get_link_pose(robot.get_link_index(name)), dtype=float)
        if pose.shape != (4, 4) or not np.isfinite(pose).all():
            raise ValueError("robot link pose must be finite 4x4")
        return pose[:3, 3]

    forward = _unit(
        np.mean(
            [
                position(f"{finger}_link4") - position(f"{finger}_link0")
                for finger in ("index", "middle", "ring", "little")
            ],
            axis=0,
        ),
        label="robot palm",
    )
    lateral_raw = position("index_link0") - position("little_link0")
    lateral = _unit(
        lateral_raw - float(np.dot(lateral_raw, forward)) * forward,
        label="robot palm",
    )
    normal = (
        _unit(np.cross(lateral, forward), label="robot palm")
        * _HAND_NORMAL_SIGN[hand]
    )
    basis = np.stack((lateral, normal, forward))
    world_vectors = np.asarray(
        [
            position(task) - position(origin)
            for origin, task in zip(origin_names, task_names, strict=True)
        ],
        dtype=float,
    )
    lengths = np.linalg.norm(world_vectors, axis=1)
    neutral_directions = (world_vectors @ basis.T) / lengths[:, None]
    return RobotVectorGeometry(basis, lengths, neutral_directions)
