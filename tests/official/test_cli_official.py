from __future__ import annotations

from pathlib import Path
import importlib
import socket

import pytest

import l20_official.cli as cli
from l20_official.cli import main, parser
from l20_official.springvr_frames import SpringVrPreflight
from l20_official.springvr_protocol import SpringVrFrame

from .pico_packets import anatomical_hand, make_pico_frame


def test_gui_defaults_to_manual_and_simulated_tactile() -> None:
    args = parser().parse_args(["gui", "--hand", "right", "--frames", "5"])
    assert args.input == "manual"
    assert args.tactile == "simulated"
    assert args.springvr_retarget == "direct"
    assert args.viewer
    assert args.dashboard


def test_gui_parser_accepts_pico_and_official_udp_defaults() -> None:
    args = parser().parse_args(["gui", "--input", "pico"])

    assert args.input == "pico"
    assert (args.pico_host, args.pico_port) == ("0.0.0.0", 15030)
    assert args.pico_auto_arm is None


def test_gui_pico_options_are_forwarded_and_default_auto_arm_only_in_pico_mode(
    monkeypatch,
) -> None:
    captured = []
    monkeypatch.setattr(
        cli, "_run_runtime", lambda config, _frames: captured.append(config) or 0
    )

    assert main(["gui", "--input", "manual", "--frames", "1"]) == 0
    assert main(["gui", "--input", "pico", "--frames", "1"]) == 0
    assert main(
        [
            "gui",
            "--input",
            "pico",
            "--pico-host",
            "127.0.0.1",
            "--pico-port",
            "16030",
            "--no-pico-auto-arm",
            "--frames",
            "1",
        ]
    ) == 0

    assert not captured[0].pico_auto_arm
    assert captured[1].pico_auto_arm
    assert (captured[1].pico_host, captured[1].pico_port) == ("0.0.0.0", 15030)
    assert not captured[2].pico_auto_arm
    assert (captured[2].pico_host, captured[2].pico_port) == ("127.0.0.1", 16030)


def test_pico_listen_parser_uses_official_defaults() -> None:
    args = parser().parse_args(["pico-listen"])

    assert (args.host, args.port) == ("0.0.0.0", 15030)
    assert args.hand == "right"
    assert args.count == 0
    assert args.timeout is None


@pytest.mark.parametrize(
    "argv",
    [
        ["pico-listen", "--hand", "both"],
        ["pico-listen", "--port", "not-a-port"],
        ["pico-listen", "--count", "-1"],
    ],
    ids=("choice", "type", "count"),
)
def test_pico_listen_argparse_errors_state_hardware_boundary(
    capsys, argv: list[str]
) -> None:
    with pytest.raises(SystemExit) as exited:
        main(argv)

    assert exited.value.code == 2
    assert "hardware_output=false" in capsys.readouterr().err


@pytest.mark.parametrize(
    "argv",
    [
        ["pico-listen", "--unknown-option"],
        ["pico-listen", "unexpected-positional"],
    ],
    ids=("unknown-option", "unexpected-positional"),
)
def test_pico_listen_root_parser_errors_state_hardware_boundary(
    capsys, argv: list[str]
) -> None:
    with pytest.raises(SystemExit) as exited:
        main(argv)

    assert exited.value.code == 2
    assert "hardware_output=false" in capsys.readouterr().err


def test_unrelated_subcommand_root_parser_error_omits_pico_hardware_boundary(
    capsys,
) -> None:
    with pytest.raises(SystemExit) as exited:
        main(["validate", "--unknown-option"])

    assert exited.value.code == 2
    assert "hardware_output=false" not in capsys.readouterr().err


def test_pico_listen_distinguishes_discovery_and_hand_filter_before_pose_count(
    monkeypatch, capsys
) -> None:
    frames = [
        None,
        anatomical_hand("left", sequence=1, received_at=10.0),
        anatomical_hand("right", sequence=1, received_at=10.01),
    ]

    class Receiver:
        address = ("0.0.0.0", 15030)

        def __init__(self, host, port):
            assert (host, port) == self.address

        def __enter__(self):
            return self

        def __exit__(self, *_args):
            return None

        def receive_once(self, *, timeout=None):
            assert timeout == 0.25
            return frames.pop(0)

    monkeypatch.setattr(cli, "PicoUdpReceiver", Receiver)

    assert main(["pico-listen", "--count", "1", "--timeout", "0.25"]) == 0
    output = capsys.readouterr().out
    assert "discovery_or_non_pose=true" in output
    assert "discovery=true" not in output
    assert "filtered_hand=left" in output
    assert "selected_hand=right" in output
    assert "seq=1" in output
    assert "valid_joints=26" in output
    assert "total=2" in output and "valid=1" in output and "rejected=1" in output
    assert all("hardware_output=false" in line for line in output.splitlines())


def test_pico_listen_tracking_lost_does_not_increment_pose_count(
    monkeypatch, capsys
) -> None:
    frames = [
        make_pico_frame(
            sequence=1,
            tracked=False,
            joint_mask=0,
            received_at=10.0,
        ),
        anatomical_hand(sequence=2, received_at=10.01),
    ]

    class Receiver:
        address = ("127.0.0.1", 15030)

        def __init__(self, *_args):
            pass

        def __enter__(self):
            return self

        def __exit__(self, *_args):
            return None

        def receive_once(self, *, timeout=None):
            return frames.pop(0)

    monkeypatch.setattr(cli, "PicoUdpReceiver", Receiver)

    assert main(["pico-listen", "--count", "1"]) == 0
    output = capsys.readouterr().out
    assert "tracking_lost=true" in output
    assert "seq=2" in output
    assert output.count("seq=2") == 1
    assert all("hardware_output=false" in line for line in output.splitlines())


def test_pico_listen_discovery_only_then_timeout_is_nonzero(
    monkeypatch, capsys
) -> None:
    items = [None, socket.timeout("no pose")]

    class Receiver:
        address = ("0.0.0.0", 15030)

        def __init__(self, *_args):
            pass

        def __enter__(self):
            return self

        def __exit__(self, *_args):
            return None

        def receive_once(self, *, timeout=None):
            item = items.pop(0)
            if isinstance(item, BaseException):
                raise item
            return item

    monkeypatch.setattr(cli, "PicoUdpReceiver", Receiver)

    assert main(["pico-listen", "--count", "1", "--timeout", "0.01"]) == 1
    captured = capsys.readouterr()
    assert "discovery_or_non_pose=true" in captured.out
    assert "discovery=true" not in captured.out
    assert "timeout" in captured.err.lower()
    assert "hardware_output=false" in captured.err


@pytest.mark.parametrize("failure", ["bind", "decode", "receive"])
def test_pico_listen_errors_always_state_hardware_boundary(
    monkeypatch, capsys, failure: str
) -> None:
    class Receiver:
        address = ("0.0.0.0", 15030)

        def __init__(self, *_args):
            if failure == "bind":
                raise OSError("bind failed")

        def __enter__(self):
            return self

        def __exit__(self, *_args):
            return None

        def receive_once(self, *, timeout=None):
            if failure == "decode":
                raise ValueError("invalid packet")
            raise OSError("receive failed")

    monkeypatch.setattr(cli, "PicoUdpReceiver", Receiver)

    assert main(["pico-listen", "--count", "1"]) == 1
    error = capsys.readouterr().err.lower()
    assert failure in error or "invalid packet" in error
    assert "hardware_output=false" in error


@pytest.mark.parametrize(
    "argv",
    [
        ["gui", "--input", "pico", "--pico-port", "-1", "--frames", "1"],
        ["gui", "--input", "pico", "--pico-port", "65536", "--frames", "1"],
        ["pico-listen", "--port", "-1", "--count", "1"],
        ["pico-listen", "--port", "65536", "--count", "1"],
    ],
)
def test_pico_cli_invalid_ports_fail_with_hardware_boundary(
    capsys, argv: list[str]
) -> None:
    assert main(argv) == 1
    error = capsys.readouterr().err.lower()
    assert "port" in error
    assert "hardware_output=false" in error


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
