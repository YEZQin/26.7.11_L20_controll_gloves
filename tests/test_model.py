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
