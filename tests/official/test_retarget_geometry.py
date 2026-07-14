from __future__ import annotations

import math
from types import SimpleNamespace

import numpy as np
import pytest

from l20_official.retarget_geometry import (
    RobotVectorGeometry,
    aligned_vector_reference,
    measure_robot_geometry,
)


HUMAN_INDICES = np.asarray(
    (
        (1, 2, 5, 6, 9, 10, 13, 14, 17, 18),
        (4, 4, 8, 8, 12, 12, 16, 16, 20, 20),
    ),
    dtype=np.intp,
)


def mano_hand() -> np.ndarray:
    points = np.zeros((21, 3), dtype=np.float32)
    points[1:5] = (
        (0.60, 0.00, 0.25),
        (0.82, 0.03, 0.55),
        (0.96, 0.08, 0.86),
        (1.02, 0.14, 1.15),
    )
    for indices, lateral, forward in (
        ((5, 6, 7, 8), 0.48, 0.55),
        ((9, 10, 11, 12), 0.00, 0.62),
        ((13, 14, 15, 16), -0.40, 0.56),
        ((17, 18, 19, 20), -0.72, 0.46),
    ):
        for offset, index in enumerate(indices):
            points[index] = (
                lateral - 0.015 * offset * np.sign(lateral),
                0.035 * offset,
                forward + 0.34 * offset,
            )
    return points


def geometry() -> RobotVectorGeometry:
    return RobotVectorGeometry(
        np.asarray(((1, 0, 0), (0, -1, 0), (0, 0, 1)), dtype=float),
        np.linspace(0.04, 0.085, 10),
    )


def test_reference_is_invariant_to_camera_translation_rotation_and_scale() -> None:
    points = mano_hand()
    angle = math.radians(37)
    rotation = np.asarray(
        (
            (math.cos(angle), -math.sin(angle), 0),
            (math.sin(angle), math.cos(angle), 0),
            (0, 0, 1),
        ),
        dtype=np.float32,
    )
    transformed = points @ rotation.T * 2.7 + np.asarray((3.0, -5.0, 8.0))

    expected = aligned_vector_reference(points, HUMAN_INDICES, geometry(), "right")
    actual = aligned_vector_reference(
        transformed, HUMAN_INDICES, geometry(), "right"
    )

    np.testing.assert_allclose(actual, expected, atol=1e-5)
    assert actual.shape == (10, 3)
    assert actual.dtype == np.float32


def test_mirrored_left_and_right_hands_have_matching_local_reference() -> None:
    right = mano_hand()
    left = right.copy()
    left[:, 0] *= -1

    right_reference = aligned_vector_reference(
        right, HUMAN_INDICES, geometry(), "right"
    )
    left_reference = aligned_vector_reference(
        left, HUMAN_INDICES, geometry(), "left"
    )

    np.testing.assert_allclose(left_reference, right_reference, atol=1e-6)


@pytest.mark.parametrize(
    "points,indices,error",
    [
        (np.zeros((21, 3)), HUMAN_INDICES, "degenerate palm"),
        (np.full((21, 3), np.nan), HUMAN_INDICES, "finite 21x3"),
        (mano_hand(), np.zeros((3, 10), dtype=int), "2x10"),
    ],
)
def test_invalid_human_geometry_is_rejected(points, indices, error: str) -> None:
    with pytest.raises(ValueError, match=error):
        aligned_vector_reference(points, indices, geometry(), "right")


def test_zero_configured_human_vector_is_rejected() -> None:
    points = mano_hand()
    points[4] = points[1]
    with pytest.raises(ValueError, match="target vector"):
        aligned_vector_reference(points, HUMAN_INDICES, geometry(), "right")


@pytest.mark.parametrize(
    "basis,lengths,error",
    [
        (np.ones((3, 3)), np.ones(10), "orthonormal"),
        (np.eye(3), np.zeros(10), "positive"),
        (np.eye(2), np.ones(10), "3x3"),
        (np.eye(3), np.ones(9), "10"),
    ],
)
def test_robot_geometry_requires_orthonormal_basis_and_positive_lengths(
    basis, lengths, error: str
) -> None:
    with pytest.raises(ValueError, match=error):
        RobotVectorGeometry(basis, lengths)


class FakeRobot:
    q0 = np.zeros(1)

    def __init__(self) -> None:
        self.positions = {
            "index_link0": np.asarray((0.04, 0.0, 0.0)),
            "middle_link0": np.asarray((0.0, 0.0, 0.0)),
            "ring_link0": np.asarray((-0.02, 0.0, 0.0)),
            "little_link0": np.asarray((-0.04, 0.0, 0.0)),
            "index_link4": np.asarray((0.04, 0.0, 0.10)),
            "middle_link4": np.asarray((0.0, 0.0, 0.11)),
            "ring_link4": np.asarray((-0.02, 0.0, 0.10)),
            "little_link4": np.asarray((-0.04, 0.0, 0.09)),
            "thumb_link0": np.asarray((0.06, 0.0, 0.0)),
            "thumb_link2": np.asarray((0.07, 0.0, 0.02)),
            "thumb_link5": np.asarray((0.09, 0.0, 0.08)),
            "index_link1": np.asarray((0.04, 0.0, 0.02)),
            "middle_link1": np.asarray((0.0, 0.0, 0.02)),
            "ring_link1": np.asarray((-0.02, 0.0, 0.02)),
            "little_link1": np.asarray((-0.04, 0.0, 0.02)),
        }
        self.computed = False

    def compute_forward_kinematics(self, qpos: np.ndarray) -> None:
        self.computed = bool(np.array_equal(qpos, self.q0))

    def get_link_index(self, name: str) -> str:
        return name

    def get_link_pose(self, index: str) -> np.ndarray:
        pose = np.eye(4)
        pose[:3, 3] = self.positions[index]
        return pose


def test_measure_robot_geometry_uses_zero_pose_links_and_hand_convention() -> None:
    robot = FakeRobot()
    engine = SimpleNamespace(optimizer=SimpleNamespace(robot=robot))
    origins = (
        "thumb_link0", "thumb_link2", "index_link0", "index_link1",
        "middle_link0", "middle_link1", "ring_link0", "ring_link1",
        "little_link0", "little_link1",
    )
    tasks = (
        "thumb_link5", "thumb_link5", "index_link4", "index_link4",
        "middle_link4", "middle_link4", "ring_link4", "ring_link4",
        "little_link4", "little_link4",
    )

    measured = measure_robot_geometry(engine, origins, tasks, "right")

    assert robot.computed
    np.testing.assert_allclose(measured.palm_basis @ measured.palm_basis.T, np.eye(3))
    assert measured.vector_lengths.shape == (10,)
    assert np.all(measured.vector_lengths > 0)
    assert not measured.palm_basis.flags.writeable
    assert not measured.vector_lengths.flags.writeable
