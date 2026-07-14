"""Palm-local human vectors aligned to the official L20 URDF geometry."""

from __future__ import annotations

from dataclasses import dataclass
from typing import Any, Literal, Sequence

import numpy as np


Hand = Literal["left", "right"]
_HAND_NORMAL_SIGN = {"right": 1.0, "left": -1.0}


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

    def __post_init__(self) -> None:
        basis = _frozen_array(self.palm_basis, (3, 3), "palm basis")
        lengths = _frozen_array(self.vector_lengths, (10,), "vector lengths")
        if not np.allclose(basis @ basis.T, np.eye(3), atol=1e-6):
            raise ValueError("palm basis must be orthonormal")
        if not np.isclose(abs(float(np.linalg.det(basis))), 1.0, atol=1e-6):
            raise ValueError("palm basis must be orthonormal")
        if np.any(lengths <= 0.0):
            raise ValueError("vector lengths must be positive")
        object.__setattr__(self, "palm_basis", basis)
        object.__setattr__(self, "vector_lengths", lengths)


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


def aligned_vector_reference(
    landmarks: object,
    human_indices: object,
    geometry: RobotVectorGeometry,
    hand: Hand,
) -> np.ndarray:
    """Return ten scale- and camera-pose-independent vectors in robot coordinates."""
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
    local_directions = (world_vectors @ human_basis.T) / lengths[:, None]
    reference = (
        local_directions * geometry.vector_lengths[:, None]
    ) @ geometry.palm_basis
    if reference.shape != (10, 3) or not np.isfinite(reference).all():
        raise ValueError("aligned reference must be finite 10x3")
    return np.ascontiguousarray(reference, dtype=np.float32)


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
    robot.compute_forward_kinematics(np.asarray(robot.q0, dtype=float))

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
    lengths = np.asarray(
        [
            np.linalg.norm(position(task) - position(origin))
            for origin, task in zip(origin_names, task_names, strict=True)
        ],
        dtype=float,
    )
    return RobotVectorGeometry(basis, lengths)
