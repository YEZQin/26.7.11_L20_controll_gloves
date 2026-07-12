from pathlib import Path

import pytest

from l20_sim.mjcf import ModelValidationError, validate_l20_mjcf
from l20_sim.model import validate_l20_model
from l20_sim.paths import mjcf_path, urdf_path


@pytest.mark.parametrize("hand", ["left", "right"])
def test_official_mjcf_matches_urdf(hand):
    urdf = validate_l20_model(urdf_path(hand))
    mjcf = validate_l20_mjcf(mjcf_path(hand), urdf)
    assert set(mjcf.joints) == set(urdf.revolute)
    assert set(mjcf.actuator_joints) == set(urdf.revolute)
    assert len(mjcf.actuator_joints) == 21
    assert mjcf.mesh_count == 27


def test_mjcf_validation_rejects_missing_file(tmp_path: Path):
    urdf = validate_l20_model(urdf_path("right"))
    with pytest.raises(ModelValidationError, match="MJCF does not exist"):
        validate_l20_mjcf(tmp_path / "missing.xml", urdf)


def test_mjcf_path_rejects_unknown_hand():
    with pytest.raises(ValueError, match="left or right"):
        mjcf_path("centre")
