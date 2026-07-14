from __future__ import annotations

from pathlib import Path

from l20_official import cli
from types import SimpleNamespace


def test_gui_accepts_camera_source_without_changing_default() -> None:
    args = cli.parser().parse_args([
        "gui", "--input", "camera", "--camera", "1", "--camera-width", "640", "--camera-height", "480"
    ])
    assert (args.input, args.camera, args.camera_width, args.camera_height) == ("camera", "1", 640, 480)
    assert cli.parser().parse_args(["gui"]).input == "manual"


def test_gui_camera_auto_arm_reaches_runtime_config(monkeypatch) -> None:
    captured = {}
    monkeypatch.setattr(
        cli, "_run_runtime",
        lambda config, frames: captured.update(config=config, frames=frames) or 0,
    )
    assert cli.main(["gui", "--input", "camera", "--camera", "video.mp4", "--camera-auto-arm"]) == 0
    assert captured["config"].camera == "video.mp4"
    assert captured["config"].camera_auto_arm is True


def test_gui_camera_defaults_to_auto_arm_but_allows_explicit_opt_out(monkeypatch) -> None:
    captured = []
    monkeypatch.setattr(
        cli, "_run_runtime",
        lambda config, _frames: captured.append(config) or 0,
    )

    assert cli.main(["gui", "--input", "camera", "--camera", "0"]) == 0
    assert captured[-1].camera_auto_arm is True

    assert cli.main(["gui", "--input", "camera", "--camera", "0", "--no-camera-auto-arm"]) == 0
    assert captured[-1].camera_auto_arm is False


def test_camera_validate_dispatches_selected_hands(monkeypatch, capsys) -> None:
    seen: list[str] = []
    monkeypatch.setattr(cli, "validate_camera_environment", lambda hand, _model: seen.append(hand))
    assert cli.main(["camera-validate", "--hand", "both"]) == 0
    assert seen == ["left", "right"]
    assert "hardware_output=false" in capsys.readouterr().out


def test_camera_smoke_uses_finite_safe_runtime(monkeypatch, tmp_path: Path, capsys) -> None:
    video = tmp_path / "hand.mp4"
    video.write_bytes(b"video")
    captured = {}

    class Result:
        frames = 12
        camera_frames = 12
        simulation_time = 0.024
        backend = "mujoco"
        mapping_profile = "sdk_urdf"
        hold = False
        hardware_output_enabled = False
        camera_alive = False
        camera_landmark_frames = 9
        camera_command_frames = 7
        final_command = type("Command", (), {"values": (200,) * 20})()

    class Runtime:
        def __init__(self, config):
            captured["config"] = config

        def run(self, *, max_frames, max_camera_frames=None):
            captured["frames"] = max_frames
            captured["camera_frames"] = max_camera_frames
            return Result()

    monkeypatch.setattr(cli, "OfficialRuntime", Runtime)
    assert cli.main(["camera-smoke", "--video", str(video), "--frames", "12"]) == 0
    assert captured["frames"] is None
    assert captured["camera_frames"] == 12
    assert captured["config"].input == "camera"
    assert captured["config"].camera_auto_arm
    assert captured["config"].viewer is False
    assert captured["config"].gui is False
    output = capsys.readouterr().out
    assert "landmark_frames=9" in output
    assert "command_frames=7" in output


def test_camera_smoke_show_opens_viewer_dashboard_and_keeps_auto_arm(
    monkeypatch, tmp_path: Path
) -> None:
    video = tmp_path / "hand.mp4"
    video.write_bytes(b"video")
    captured = {}

    class Result:
        frames = 12
        camera_frames = 12
        camera_landmark_frames = 10
        camera_command_frames = 8
        camera_alive = False
        backend = "mujoco"
        final_command = type("Command", (), {"values": (200,) * 20})()

    class Runtime:
        def __init__(self, config):
            captured["config"] = config

        def run(self, **_kwargs):
            return Result()

    monkeypatch.setattr(cli, "OfficialRuntime", Runtime)

    assert cli.main(
        [
            "camera-smoke", "--hand", "left", "--video", str(video),
            "--frames", "12", "--show",
        ]
    ) == 0

    config = captured["config"]
    assert config.hand == "left"
    assert config.camera == str(video)
    assert config.camera_auto_arm is True
    assert config.viewer is True
    assert config.gui is True


def test_camera_smoke_fails_when_video_has_no_control_frames(monkeypatch, tmp_path: Path) -> None:
    video = tmp_path / "hand.mp4"
    video.write_bytes(b"video")

    class Result:
        frames = 12
        camera_frames = 12
        camera_landmark_frames = 12
        camera_command_frames = 0
        camera_alive = False
        backend = "mujoco"
        final_command = type("Command", (), {"values": (255,) * 20})()

    class Runtime:
        def __init__(self, _config):
            pass

        def run(self, **_kwargs):
            return Result()

    monkeypatch.setattr(cli, "OfficialRuntime", Runtime)
    assert cli.main(["camera-smoke", "--video", str(video), "--frames", "12"]) == 1


def test_setup_script_pins_upstream_commit_and_linux_dependencies() -> None:
    text = (Path(__file__).parents[2] / "scripts" / "setup_camera_wsl.ps1").read_text(encoding="utf-8")
    assert "3f56141bc8bd2760d5e452e382937269554ebb21" in text
    for package in ("torch==2.13.0", "pin==4.1.0", "nlopt==2.10.0"):
        assert package in text
    assert "-m ensurepip --upgrade" in text
    assert ".upstream/dex-retargeting" in text
    assert "rev-parse HEAD" in text
    assert "download.pytorch.org/whl/cpu" in text
    assert "camera-model-install" in text


def test_camera_validation_replaces_non_utf8_wsl_output(monkeypatch, tmp_path: Path) -> None:
    model = tmp_path / "model.task"
    model.write_bytes(b"model")
    captured = {}
    monkeypatch.setattr(cli, "verify_hand_model", lambda _path: None)

    def run(*args, **kwargs):
        captured.update(kwargs)
        return SimpleNamespace(returncode=0, stdout="ok", stderr="")

    monkeypatch.setattr(cli.subprocess, "run", run)
    cli.validate_camera_environment("right", model)
    assert captured["encoding"] == "utf-8"
    assert captured["errors"] == "replace"
