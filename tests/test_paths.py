from pathlib import Path

import pytest

from l20_sim.paths import mjcf_path, project_root, urdf_path


def test_resource_root_can_be_overridden_for_installed_or_deployed_layout(tmp_path: Path, monkeypatch):
    for name in ("assets", "config", "data"):
        (tmp_path / name).mkdir()
    monkeypatch.setenv("L20_SIM_RESOURCE_ROOT", str(tmp_path))
    assert project_root() == tmp_path.resolve()


def test_invalid_resource_override_is_rejected(tmp_path: Path, monkeypatch):
    monkeypatch.setenv("L20_SIM_RESOURCE_ROOT", str(tmp_path))
    with pytest.raises(RuntimeError, match="assets, config, and data"):
        project_root()


@pytest.mark.parametrize("hand", ["left", "right"])
def test_mjcf_path_is_beside_official_urdf(hand):
    assert mjcf_path(hand).parent == urdf_path(hand).parent
    assert mjcf_path(hand).name == f"linkerhand_l20_{hand}.xml"
