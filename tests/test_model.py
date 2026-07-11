from pathlib import Path

import pytest

from l20_sim.model import ModelValidationError, inspect_urdf, validate_l20_model
from l20_sim.paths import urdf_path


@pytest.mark.parametrize("hand", ["left", "right"])
def test_official_l20_model_has_expected_topology_and_meshes(hand):
    model = validate_l20_model(urdf_path(hand))
    assert len(model.joints) == 26
    assert len(model.revolute) == 21
    assert len(model.fixed) == 5
    assert len(model.mimics) == 5
    assert len(model.independent_revolute) == 16
    assert model.missing_meshes == ()
    assert all(path.is_file() for path in model.mesh_paths)


def test_mimics_reference_existing_revolute_joints():
    model = validate_l20_model(urdf_path("right"))
    sources = {mimic.source for mimic in model.mimics.values()}
    assert sources == {
        "thumb_joint3",
        "index_joint2",
        "middle_joint2",
        "ring_joint2",
        "little_joint2",
    }
    assert model.mimics["index_joint3"].multiplier == pytest.approx(1.06399)


def test_invalid_hand_name_is_actionable():
    with pytest.raises(ValueError, match="left or right"):
        urdf_path("up")


def test_missing_mesh_reports_resolved_path(tmp_path: Path):
    path = tmp_path / "broken.urdf"
    path.write_text(
        '<robot name="broken"><link name="base"><visual><geometry>'
        '<mesh filename="meshes/not_present.STL"/>'
        '</geometry></visual></link></robot>',
        encoding="utf-8",
    )
    model = inspect_urdf(path)
    assert model.missing_meshes == (tmp_path / "meshes" / "not_present.STL",)
    with pytest.raises(ModelValidationError, match="not_present.STL"):
        validate_l20_model(path)


def test_same_joint_counts_with_wrong_l20_name_are_rejected(tmp_path: Path):
    original = urdf_path("right").read_text(encoding="utf-8")
    broken = original.replace('name="thumb_joint0"', 'name="thumb_jointX"', 1)
    path = tmp_path / "wrong-name.urdf"
    path.write_text(broken, encoding="utf-8")
    with pytest.raises(ModelValidationError, match="joint names"):
        validate_l20_model(path)


def test_non_finite_joint_limit_is_rejected(tmp_path: Path):
    original = urdf_path("right").read_text(encoding="utf-8")
    broken = original.replace('lower="-0.297"', 'lower="nan"', 1)
    path = tmp_path / "nan-limit.urdf"
    path.write_text(broken, encoding="utf-8")
    with pytest.raises(ModelValidationError, match="finite ordered limits.*thumb_joint0"):
        validate_l20_model(path)


def test_malformed_joint_number_has_contextual_model_error(tmp_path: Path):
    original = urdf_path("right").read_text(encoding="utf-8")
    broken = original.replace('lower="-0.297"', 'lower="not-a-number"', 1)
    path = tmp_path / "bad-number.urdf"
    path.write_text(broken, encoding="utf-8")
    with pytest.raises(ModelValidationError, match="thumb_joint0.*numeric"):
        inspect_urdf(path)


@pytest.mark.parametrize(
    "old,new",
    [
        ('lower="-0.297"', 'lower="-0.296"'),
        ('multiplier="1.06399"', 'multiplier="1.05"'),
    ],
)
def test_numerically_modified_official_urdf_is_rejected(tmp_path: Path, old: str, new: str):
    original = urdf_path("right").read_text(encoding="utf-8")
    path = tmp_path / "modified-official.urdf"
    path.write_text(original.replace(old, new, 1), encoding="utf-8")
    with pytest.raises(ModelValidationError, match="pinned official URDF content"):
        validate_l20_model(path)
