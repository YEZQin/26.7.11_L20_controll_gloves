from pathlib import Path

import pytest

from l20_sim.paths import project_root


def test_resource_root_can_be_overridden_for_installed_or_deployed_layout(tmp_path: Path, monkeypatch):
    for name in ("assets", "config", "data"):
        (tmp_path / name).mkdir()
    monkeypatch.setenv("L20_SIM_RESOURCE_ROOT", str(tmp_path))
    assert project_root() == tmp_path.resolve()


def test_invalid_resource_override_is_rejected(tmp_path: Path, monkeypatch):
    monkeypatch.setenv("L20_SIM_RESOURCE_ROOT", str(tmp_path))
    with pytest.raises(RuntimeError, match="assets, config, and data"):
        project_root()
