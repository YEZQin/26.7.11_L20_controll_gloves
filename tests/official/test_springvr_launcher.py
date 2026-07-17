from __future__ import annotations

from dataclasses import FrozenInstanceError
import hashlib
import json
from pathlib import Path
from types import SimpleNamespace

import pytest

from l20_official.springvr_frames import SpringVrAction, SpringVrPreflight
from l20_official.springvr_launcher import (
    DEFAULT_SDK_ROOT,
    MIIGLOVE_RELATIVE_PATH,
    MiigloveLauncher,
    resolve_sdk_root,
    verify_sdk,
)


PROJECT_ROOT = Path(__file__).resolve().parents[2]


def _write_sdk(root: Path) -> Path:
    files = {
        "README.md": b"readme",
        "SpringVR_SDK_20221116_Unity2021.3.13.unitypackage": b"unity-package",
        MIIGLOVE_RELATIVE_PATH: b"miiglove-executable",
        "Miiglove.2022.11.10/Miiglove/Miiglove.2022.11.10_Data/Plugins/x86_64/SpringVR_Comm.dll": b"communication-dll",
    }
    manifest = {"version": 1, "files": {}}
    for relative, payload in files.items():
        target = root / Path(relative)
        target.parent.mkdir(parents=True, exist_ok=True)
        target.write_bytes(payload)
        manifest["files"][relative] = {
            "size": len(payload),
            "sha256": hashlib.sha256(payload).hexdigest().upper(),
        }
    manifest_path = root / "test-manifest.json"
    manifest_path.write_text(json.dumps(manifest), encoding="utf-8")
    return manifest_path


def _completed(stdout: str = "", returncode: int = 0) -> SimpleNamespace:
    return SimpleNamespace(stdout=stdout, stderr="", returncode=returncode)


def _run_with_tasklist(tasklist_output: str):
    calls: list[list[str]] = []

    def run(args: list[str], **kwargs: object) -> SimpleNamespace:
        calls.append(args)
        assert isinstance(args, list)
        assert kwargs.get("shell", False) is False
        if args[0].casefold().endswith("powershell.exe"):
            return _completed(
                '{"devices":[{"status":"OK","driver_version":"1.2.3"}],"libusb0":"Running"}'
            )
        return _completed(tasklist_output)

    return run, calls


def test_explicit_sdk_root_beats_environment_and_bundled_default(
    tmp_path: Path,
) -> None:
    explicit = tmp_path / "explicit"
    environment = {"SPRINGVR_SDK_ROOT": str(tmp_path / "environment")}

    assert resolve_sdk_root(explicit, environ=environment) == explicit.resolve()
    assert resolve_sdk_root(None, environ=environment) == (tmp_path / "environment").resolve()
    assert DEFAULT_SDK_ROOT == PROJECT_ROOT / "Spring_SDK"
    assert resolve_sdk_root(None, environ={}) == DEFAULT_SDK_ROOT.resolve()


def test_verify_sdk_rejects_one_changed_byte(tmp_path: Path) -> None:
    manifest = _write_sdk(tmp_path)
    fingerprint = verify_sdk(tmp_path, manifest_path=manifest)
    assert len(fingerprint) == 64

    readme = tmp_path / "README.md"
    readme.write_bytes(b"Readme")
    with pytest.raises(ValueError, match="README.md.*SHA-256"):
        verify_sdk(tmp_path, manifest_path=manifest)


def test_existing_miiglove_process_is_reused_without_popen(tmp_path: Path) -> None:
    manifest = _write_sdk(tmp_path)
    run, calls = _run_with_tasklist(
        '"Miiglove.2022.11.10.exe","1234","Console","1","64,000 K"\r\n'
    )
    popen_calls: list[object] = []

    result = MiigloveLauncher(
        tmp_path,
        manifest_path=manifest,
        run=run,
        popen=lambda *args, **kwargs: popen_calls.append((args, kwargs)),
    ).check_and_launch()

    assert result.sdk_ok
    assert result.usb_ok
    assert result.miiglove_running
    assert not result.launched
    assert popen_calls == []
    assert calls[-1] == [
        "tasklist",
        "/FI",
        "IMAGENAME eq Miiglove.2022.11.10.exe",
        "/FO",
        "CSV",
        "/NH",
    ]


def test_missing_process_launches_only_verified_exe_with_argument_list_and_cwd(
    tmp_path: Path,
) -> None:
    manifest = _write_sdk(tmp_path)
    run, _calls = _run_with_tasklist("INFO: No tasks are running which match the specified criteria.\r\n")
    popen_calls: list[tuple[list[str], dict[str, object]]] = []

    def popen(args: list[str], **kwargs: object) -> object:
        popen_calls.append((args, kwargs))
        return object()

    result = MiigloveLauncher(
        tmp_path, manifest_path=manifest, run=run, popen=popen
    ).check_and_launch()

    exe = (tmp_path / Path(MIIGLOVE_RELATIVE_PATH)).resolve()
    assert result.sdk_ok
    assert not result.miiglove_running
    assert result.launched
    assert popen_calls == [([str(exe)], {"cwd": str(exe.parent)})]


def test_usb_failure_never_launches_even_when_sdk_and_process_checks_succeed(
    tmp_path: Path,
) -> None:
    manifest = _write_sdk(tmp_path)
    popen_calls: list[object] = []

    def run(args: list[str], **_kwargs: object) -> SimpleNamespace:
        if args[0].casefold().endswith("powershell.exe"):
            return _completed('{"devices":[],"libusb0":"Stopped"}')
        return _completed("")

    result = MiigloveLauncher(
        tmp_path,
        manifest_path=manifest,
        run=run,
        popen=lambda *args, **kwargs: popen_calls.append((args, kwargs)),
    ).check_and_launch()

    assert result.sdk_ok and not result.usb_ok
    assert not result.launched
    assert popen_calls == []


def test_read_only_check_never_launches_miiglove(tmp_path: Path) -> None:
    manifest = _write_sdk(tmp_path)
    run, _calls = _run_with_tasklist("")
    popen_calls: list[object] = []
    result = MiigloveLauncher(
        tmp_path,
        manifest_path=manifest,
        run=run,
        popen=lambda *args, **kwargs: popen_calls.append((args, kwargs)),
    ).check()
    assert result.sdk_ok and result.usb_ok
    assert not result.launched and not result.miiglove_running
    assert popen_calls == []


def test_tasklist_oserror_never_launches_miiglove(tmp_path: Path) -> None:
    manifest = _write_sdk(tmp_path)

    def run(args: list[str], **_kwargs: object) -> SimpleNamespace:
        if args[0].casefold().endswith("powershell.exe"):
            return _completed('{"devices":[],"libusb0":"Stopped"}')
        raise OSError("tasklist unavailable")

    popen_calls: list[object] = []
    result = MiigloveLauncher(
        tmp_path,
        manifest_path=manifest,
        run=run,
        popen=lambda *args, **kwargs: popen_calls.append((args, kwargs)),
    ).check_and_launch()

    assert not result.launched
    assert popen_calls == []
    assert "process check unavailable: tasklist unavailable" in result.message


def test_tasklist_nonzero_exit_never_launches_and_reports_failure(
    tmp_path: Path,
) -> None:
    manifest = _write_sdk(tmp_path)

    def run(args: list[str], **_kwargs: object) -> SimpleNamespace:
        if args[0].casefold().endswith("powershell.exe"):
            return _completed('{"devices":[],"libusb0":"Stopped"}')
        return SimpleNamespace(stdout="", stderr="Access denied", returncode=5)

    popen_calls: list[object] = []
    result = MiigloveLauncher(
        tmp_path,
        manifest_path=manifest,
        run=run,
        popen=lambda *args, **kwargs: popen_calls.append((args, kwargs)),
    ).check_and_launch()

    assert not result.launched
    assert popen_calls == []
    assert "process check failed: Access denied" in result.message


def test_changed_executable_is_never_launched(tmp_path: Path) -> None:
    manifest = _write_sdk(tmp_path)
    exe = tmp_path / Path(MIIGLOVE_RELATIVE_PATH)
    exe.write_bytes(exe.read_bytes()[:-1] + b"X")
    run, _calls = _run_with_tasklist("")
    popen_calls: list[object] = []

    result = MiigloveLauncher(
        tmp_path,
        manifest_path=manifest,
        run=run,
        popen=lambda *args, **kwargs: popen_calls.append((args, kwargs)),
    ).check_and_launch()

    assert not result.sdk_ok
    assert not result.launched
    assert popen_calls == []


def test_manifest_that_does_not_pin_executable_is_never_launched(
    tmp_path: Path,
) -> None:
    manifest = _write_sdk(tmp_path)
    payload = json.loads(manifest.read_text(encoding="utf-8"))
    del payload["files"][MIIGLOVE_RELATIVE_PATH]
    manifest.write_text(json.dumps(payload), encoding="utf-8")
    run, _calls = _run_with_tasklist("")
    popen_calls: list[object] = []

    result = MiigloveLauncher(
        tmp_path,
        manifest_path=manifest,
        run=run,
        popen=lambda *args, **kwargs: popen_calls.append((args, kwargs)),
    ).check_and_launch()

    assert not result.sdk_ok
    assert not result.launched
    assert popen_calls == []


def test_frame_control_values_are_exact_and_preflight_is_immutable() -> None:
    assert tuple(action.value for action in SpringVrAction) == (
        "springvr_launch_check",
        "springvr_check_udp",
        "springvr_capture_open",
        "springvr_capture_fist",
        "springvr_capture_side",
        "springvr_capture_open_zero",
        "springvr_capture_thumb_opposition",
        "springvr_reset_direct_zero",
    )
    preflight = SpringVrPreflight(False, False, "", False, False, False, "", "")
    with pytest.raises(FrozenInstanceError):
        preflight.sdk_ok = True  # type: ignore[misc]
