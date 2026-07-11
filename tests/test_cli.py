from pathlib import Path

import pytest

from l20_sim.cli import _parser, main
from l20_sim.sources import CsvSource


@pytest.mark.parametrize("hand", ["left", "right"])
def test_validate_command_reports_verified_topology(hand, capsys):
    assert main(["validate", "--hand", hand]) == 0
    output = capsys.readouterr().out
    assert f"{hand}: OK" in output
    assert "26 joints" in output
    assert "16 independent" in output


def test_generate_sample_creates_loadable_csv(tmp_path: Path, capsys):
    output = tmp_path / "sample.csv"
    assert main(["generate-sample", "--output", str(output)]) == 0
    source = CsvSource(output)
    assert len(source.samples) == 401
    assert source.duration == 4.0
    assert "401 samples" in capsys.readouterr().out


@pytest.mark.parametrize("hand", ["left", "right"])
def test_smoke_runs_real_pybullet_backend(hand, capsys):
    pytest.importorskip("pybullet")
    assert main(["smoke", "--hand", hand, "--frames", "5"]) == 0
    assert "smoke OK" in capsys.readouterr().out


def test_missing_csv_returns_actionable_nonzero_error(tmp_path: Path, capsys):
    missing = tmp_path / "missing.csv"
    assert main(["smoke", "--hand", "right", "--csv", str(missing)]) == 1
    assert "missing.csv" in capsys.readouterr().err


def test_smoke_rejects_zero_frames_instead_of_running_forever():
    with pytest.raises(SystemExit):
        _parser().parse_args(["smoke", "--frames", "0"])
