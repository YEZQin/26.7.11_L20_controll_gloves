from __future__ import annotations

from pathlib import Path
import importlib
import socket

import pytest

import l20_official.cli as cli
from l20_official.cli import main, parser
from l20_official.springvr_frames import SpringVrPreflight
from l20_official.springvr_protocol import SpringVrFrame


def test_gui_defaults_to_manual_and_simulated_tactile() -> None:
    args = parser().parse_args(["gui", "--hand", "right", "--frames", "5"])
    assert args.input == "manual"
    assert args.tactile == "simulated"
    assert args.springvr_retarget == "direct"
    assert args.viewer
    assert args.dashboard


def test_root_help_describes_six_page_control_station(capsys) -> None:
    with pytest.raises(SystemExit) as exited:
        parser().parse_args(["--help"])

    assert exited.value.code == 0
    output = capsys.readouterr().out
    assert "六页控制站" in output
    assert "五页控制站" not in output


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


def test_gui_springvr_options_are_forwarded_and_can_disable_launch(monkeypatch, tmp_path: Path) -> None:
    captured = []

    def run_runtime(config, frames):
        captured.append((config, frames))
        return 0

    monkeypatch.setattr(cli, "_run_runtime", run_runtime)
    calibration = tmp_path / "device-2-right.json"
    assert main(
        [
            "gui",
            "--input",
            "springvr",
            "--springvr-sdk-root",
            str(tmp_path),
            "--springvr-host",
            "127.0.0.1",
            "--springvr-port",
            "7654",
            "--springvr-device-id",
            "2",
            "--springvr-calibration-path",
            str(calibration),
            "--springvr-retarget",
            "calibrated",
            "--no-springvr-launch",
            "--no-viewer",
            "--no-dashboard",
            "--no-real-time",
        ]
    ) == 0
    config, frames = captured[0]
    assert frames == 0
    assert config.input == "springvr"
    assert config.springvr_sdk_root == tmp_path
    assert (config.springvr_host, config.springvr_port) == ("127.0.0.1", 7654)
    assert config.springvr_device_id == 2
    assert config.springvr_calibration_path == calibration
    assert config.springvr_retarget == "calibrated"
    assert not config.springvr_launch


def test_runtime_config_rejects_unknown_springvr_retarget_mode() -> None:
    with pytest.raises(ValueError, match="springvr_retarget"):
        cli.RuntimeConfig(springvr_retarget="automatic")


def test_gui_springvr_launch_defaults_true_only_for_springvr_mode(monkeypatch) -> None:
    captured = []
    monkeypatch.setattr(cli, "_run_runtime", lambda config, _frames: captured.append(config) or 0)

    assert main(["gui", "--input", "manual", "--frames", "1"]) == 0
    assert main(["gui", "--input", "springvr", "--frames", "1"]) == 0

    assert not captured[0].springvr_launch
    assert captured[1].springvr_launch


def test_springvr_check_prints_preflight_and_hardware_boundary(monkeypatch, capsys) -> None:
    expected = SpringVrPreflight(
        True, True, "driver=1", True, False, False, "ok", "ABC"
    )

    class Launcher:
        def __init__(self, sdk_root=None):
            assert sdk_root == Path("sdk")

        def check(self):
            return expected

        def check_and_launch(self):
            raise AssertionError("default springvr-check must not launch")

    class Receiver:
        def __init__(self, host, port):
            assert (host, port) == ("127.0.0.1", 7654)
            self.closed = False

        def close(self):
            self.closed = True

    monkeypatch.setattr(cli, "MiigloveLauncher", Launcher)
    monkeypatch.setattr(cli, "SpringVrUdpReceiver", Receiver)

    assert main(
        [
            "springvr-check",
            "--sdk-root",
            "sdk",
            "--host",
            "127.0.0.1",
            "--port",
            "7654",
        ]
    ) == 0
    output = capsys.readouterr().out
    assert "sdk_ok=true" in output
    assert "usb_ok=true" in output
    assert "miiglove_running=true" in output
    assert "udp_bound=true" in output
    assert "hardware_output=false" in output


@pytest.mark.parametrize(
    "preflight",
    [
        SpringVrPreflight(False, True, "driver=1", True, False, False, "sdk bad", ""),
        SpringVrPreflight(True, False, "driver=bad", True, False, False, "usb bad", "ABC"),
        SpringVrPreflight(True, True, "driver=1", False, False, False, "not running", "ABC"),
    ],
)
def test_springvr_check_returns_nonzero_when_required_preflight_fails(
    monkeypatch, capsys, preflight: SpringVrPreflight
) -> None:
    class Launcher:
        def __init__(self, _sdk_root=None):
            pass

        def check(self):
            return preflight

    class Receiver:
        def __init__(self, _host, _port):
            pass

        def close(self):
            pass

    monkeypatch.setattr(cli, "MiigloveLauncher", Launcher)
    monkeypatch.setattr(cli, "SpringVrUdpReceiver", Receiver)

    assert main(["springvr-check"]) == 1
    assert "hardware_output=false" in capsys.readouterr().out


def test_springvr_check_reports_udp_bind_failure_without_real_socket(
    monkeypatch, capsys
) -> None:
    expected = SpringVrPreflight(
        True, True, "driver=1", True, False, False, "ok", "ABC"
    )

    class Launcher:
        def __init__(self, _sdk_root=None):
            pass

        def check(self):
            return expected

    class Receiver:
        def __init__(self, _host, _port):
            raise OSError("address in use")

    monkeypatch.setattr(cli, "MiigloveLauncher", Launcher)
    monkeypatch.setattr(cli, "SpringVrUdpReceiver", Receiver)

    assert main(["springvr-check"]) == 1
    output = capsys.readouterr().out
    assert "udp_bound=false" in output
    assert "address in use" in output
    assert "hardware_output=false" in output


def test_springvr_check_launch_flag_is_the_only_cli_launch_path(monkeypatch, capsys) -> None:
    calls: list[str] = []
    expected = SpringVrPreflight(
        True, True, "driver=1", False, True, False, "launched", "ABC"
    )

    class Launcher:
        def __init__(self, _sdk_root=None):
            pass

        def check(self):
            raise AssertionError("--launch must use check_and_launch")

        def check_and_launch(self):
            calls.append("launch")
            return expected

    class Receiver:
        def __init__(self, _host, _port):
            pass

        def close(self):
            pass

    monkeypatch.setattr(cli, "MiigloveLauncher", Launcher)
    monkeypatch.setattr(cli, "SpringVrUdpReceiver", Receiver)

    assert main(["springvr-check", "--launch"]) == 0
    assert calls == ["launch"]
    assert "launched=true" in capsys.readouterr().out


def test_springvr_listen_parses_one_injected_packet(monkeypatch, capsys) -> None:
    frame = SpringVrFrame(
        1.0,
        2,
        1,
        0,
        "local",
        ((0.0, 0.0, 0.0),) * 8,
        (0.0,) * 53,
        ((0.0, 0.0, 0.0, 1.0),) * 48,
        7,
    )

    class Receiver:
        def __init__(self, host, port):
            assert (host, port) == ("0.0.0.0", 7652)
            self.address = (host, port)

        def __enter__(self):
            return self

        def __exit__(self, *_args):
            return None

        def receive_once(self, *, timeout=None):
            assert timeout == 0.25
            return frame

    monkeypatch.setattr(cli, "SpringVrUdpReceiver", Receiver)

    assert main(["springvr-listen", "--count", "1", "--timeout", "0.25"]) == 0
    output = capsys.readouterr().out
    assert "device=2" in output
    assert "counter=7" in output
    assert "fps=1.0" in output
    assert "coordinate_space=local" in output
    assert "hardware_output=false" in output


def test_springvr_listen_returns_nonzero_on_timeout(monkeypatch, capsys) -> None:
    class Receiver:
        address = ("0.0.0.0", 7652)

        def __init__(self, *_args):
            pass

        def __enter__(self):
            return self

        def __exit__(self, *_args):
            return None

        def receive_once(self, *, timeout=None):
            raise socket.timeout

    monkeypatch.setattr(cli, "SpringVrUdpReceiver", Receiver)

    assert main(["springvr-listen", "--count", "1", "--timeout", "0.01"]) == 1
    error = capsys.readouterr().err.lower()
    assert "timeout" in error
    assert "hardware_output=false" in error


@pytest.mark.parametrize("failure", ["decode", "command"])
def test_springvr_listen_errors_always_state_hardware_boundary(
    monkeypatch, capsys, failure: str
) -> None:
    frame = SpringVrFrame(
        1.0,
        2,
        1,
        9,
        "local",
        ((0.0, 0.0, 0.0),) * 8,
        (0.0,) * 53,
        ((0.0, 0.0, 0.0, 1.0),) * 48,
        7,
    )

    class Receiver:
        address = ("0.0.0.0", 7652)

        def __init__(self, *_args):
            pass

        def __enter__(self):
            return self

        def __exit__(self, *_args):
            return None

        def receive_once(self, *, timeout=None):
            if failure == "decode":
                raise ValueError("invalid packet")
            return frame

    monkeypatch.setattr(cli, "SpringVrUdpReceiver", Receiver)

    assert main(["springvr-listen", "--count", "1"]) == 1
    error = capsys.readouterr().err
    assert "hardware_output=false" in error


@pytest.mark.parametrize("failure", ["bind", "blocking", "receive"])
def test_springvr_listen_socket_errors_are_uniformly_fail_safe(
    monkeypatch, capsys, failure: str
) -> None:
    class Receiver:
        address = ("0.0.0.0", 7652)

        def __init__(self, *_args):
            if failure == "bind":
                raise OSError("bind failed")

        def __enter__(self):
            return self

        def __exit__(self, *_args):
            return None

        def receive_once(self, *, timeout=None):
            if failure == "blocking":
                raise BlockingIOError("temporarily unavailable")
            raise OSError("receive failed")

    monkeypatch.setattr(cli, "SpringVrUdpReceiver", Receiver)

    assert main(["springvr-listen", "--count", "1"]) == 1
    error = capsys.readouterr().err.lower()
    assert failure in error or "temporarily unavailable" in error
    assert "hardware_output=false" in error
