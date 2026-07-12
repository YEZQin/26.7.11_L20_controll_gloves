from __future__ import annotations

from pathlib import Path
import importlib

import pytest

from l20_official.cli import main, parser


def test_gui_defaults_to_manual_and_simulated_tactile() -> None:
    args = parser().parse_args(["gui", "--hand", "right", "--frames", "5"])
    assert args.input == "manual"
    assert args.tactile == "simulated"
    assert args.viewer
    assert args.dashboard


def test_validate_reports_upstream_thumb_conflict(capsys) -> None:
    assert main(["validate", "--hand", "both"]) == 0
    output = capsys.readouterr().out
    assert "sdk_urdf" in output
    assert "thumb slots 5/10" in output
    assert "hardware_output=false" in output


def test_hardware_output_flag_does_not_exist() -> None:
    with pytest.raises(SystemExit):
        parser().parse_args(["gui", "--enable-hardware"])


def test_headless_glove_replay_smoke(capsys) -> None:
    path = Path(__file__).parents[2] / "data" / "glove_sample.jsonl"
    assert main(["glove-replay", str(path), "--hand", "right", "--frames", "3"]) == 0
    assert "frames=3" in capsys.readouterr().out


def test_main_module_is_safe_for_multiprocessing_spawn() -> None:
    module = importlib.import_module("l20_official.__main__")
    assert module.main is main
