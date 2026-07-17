from __future__ import annotations

import csv
import hashlib
import json
import os
from pathlib import Path
import subprocess
from typing import Any, Callable, Mapping

from .springvr_frames import SpringVrPreflight


_PROJECT_ROOT = Path(__file__).resolve().parents[2]
DEFAULT_SDK_ROOT = _PROJECT_ROOT / "Spring_SDK"
MIIGLOVE_IMAGE_NAME = "Miiglove.2022.11.10.exe"
MIIGLOVE_RELATIVE_PATH = (
    "Miiglove.2022.11.10/Miiglove/Miiglove.2022.11.10.exe"
)
_REQUIRED_SDK_FILES = {
    "README.md",
    "SpringVR_SDK_20221116_Unity2021.3.13.unitypackage",
    MIIGLOVE_RELATIVE_PATH,
    "Miiglove.2022.11.10/Miiglove/Miiglove.2022.11.10_Data/Plugins/x86_64/SpringVR_Comm.dll",
}

_DEFAULT_MANIFEST = _PROJECT_ROOT / "config" / "springvr_sdk_manifest.json"
_HASH_CHUNK_SIZE = 1024 * 1024

Run = Callable[..., Any]
Popen = Callable[..., Any]


def resolve_sdk_root(
    explicit_root: str | Path | None = None,
    *,
    environ: Mapping[str, str] | None = None,
) -> Path:
    environment = os.environ if environ is None else environ
    selected = (
        explicit_root
        if explicit_root is not None
        else environment.get("SPRINGVR_SDK_ROOT", DEFAULT_SDK_ROOT)
    )
    return Path(selected).expanduser().resolve()


def _load_manifest(manifest_path: str | Path | None) -> dict[str, Any]:
    source = _DEFAULT_MANIFEST if manifest_path is None else Path(manifest_path)
    try:
        payload = json.loads(source.read_text(encoding="utf-8"))
    except (OSError, UnicodeError, json.JSONDecodeError) as exc:
        raise ValueError(f"cannot load SpringVR SDK manifest {source}: {exc}") from exc
    if not isinstance(payload, dict) or payload.get("version") != 1:
        raise ValueError("SpringVR SDK manifest version must be 1")
    files = payload.get("files")
    if not isinstance(files, dict) or not files:
        raise ValueError("SpringVR SDK manifest files must be a non-empty object")
    if set(files) != _REQUIRED_SDK_FILES:
        raise ValueError("SpringVR SDK manifest must pin the four required files")
    return payload


def _stream_sha256(path: Path) -> str:
    digest = hashlib.sha256()
    with path.open("rb") as stream:
        while chunk := stream.read(_HASH_CHUNK_SIZE):
            digest.update(chunk)
    return digest.hexdigest().upper()


def verify_sdk(
    sdk_root: str | Path,
    *,
    manifest_path: str | Path | None = None,
) -> str:
    root = Path(sdk_root).expanduser().resolve()
    manifest = _load_manifest(manifest_path)
    fingerprint = hashlib.sha256()
    for relative, expected in sorted(manifest["files"].items()):
        if not isinstance(relative, str) or not isinstance(expected, dict):
            raise ValueError("SpringVR SDK manifest file entry is invalid")
        expected_size = expected.get("size")
        expected_hash = expected.get("sha256")
        if (
            isinstance(expected_size, bool)
            or not isinstance(expected_size, int)
            or expected_size < 0
            or not isinstance(expected_hash, str)
            or len(expected_hash) != 64
        ):
            raise ValueError(f"SpringVR SDK manifest metadata for {relative} is invalid")
        path = (root / Path(relative)).resolve()
        try:
            path.relative_to(root)
        except ValueError as exc:
            raise ValueError(f"SpringVR SDK manifest path escapes root: {relative}") from exc
        try:
            actual_size = path.stat().st_size
        except OSError as exc:
            raise ValueError(f"SpringVR SDK file is missing: {relative}") from exc
        if actual_size != expected_size:
            raise ValueError(
                f"SpringVR SDK file size mismatch for {relative}: "
                f"expected {expected_size}, got {actual_size}"
            )
        try:
            actual_hash = _stream_sha256(path)
        except OSError as exc:
            raise ValueError(f"cannot read SpringVR SDK file: {relative}") from exc
        if actual_hash != expected_hash.upper():
            raise ValueError(f"SpringVR SDK file {relative} has a SHA-256 mismatch")
        fingerprint.update(relative.encode("utf-8"))
        fingerprint.update(b"\0")
        fingerprint.update(actual_hash.encode("ascii"))
        fingerprint.update(b"\0")
    return fingerprint.hexdigest().upper()


_PNP_SCRIPT = r"""
$devices = @(
  Get-PnpDevice -PresentOnly -ErrorAction SilentlyContinue |
    Where-Object { $_.InstanceId -like '*VID_7651&PID_7651*' } |
    ForEach-Object {
      $version = Get-PnpDeviceProperty -InstanceId $_.InstanceId `
        -KeyName 'DEVPKEY_Device_DriverVersion' -ErrorAction SilentlyContinue
      [PSCustomObject]@{
        status = [string]$_.Status
        driver_version = [string]$version.Data
      }
    }
)
$service = Get-Service -Name 'libusb0' -ErrorAction SilentlyContinue
[PSCustomObject]@{
  devices = $devices
  libusb0 = if ($null -eq $service) { 'Missing' } else { [string]$service.Status }
} | ConvertTo-Json -Depth 4 -Compress
""".strip()


def _check_usb(run: Run) -> tuple[bool, str]:
    args = [
        "powershell.exe",
        "-NoLogo",
        "-NoProfile",
        "-NonInteractive",
        "-Command",
        _PNP_SCRIPT,
    ]
    try:
        completed = run(
            args,
            capture_output=True,
            text=True,
            check=False,
            shell=False,
        )
    except OSError as exc:
        return False, f"PnP check unavailable: {exc}"
    if completed.returncode != 0:
        detail = str(getattr(completed, "stderr", "")).strip()
        return False, f"PnP check failed{': ' + detail if detail else ''}"
    try:
        payload = json.loads(completed.stdout)
    except (TypeError, json.JSONDecodeError):
        return False, "PnP check returned invalid JSON"
    if not isinstance(payload, dict):
        return False, "PnP check returned invalid JSON"
    devices = payload.get("devices", [])
    if isinstance(devices, dict):
        devices = [devices]
    if not isinstance(devices, list):
        devices = []
    connected = [device for device in devices if isinstance(device, dict)]
    usb_ok = any(str(device.get("status", "")).casefold() == "ok" for device in connected)
    versions = sorted(
        {
            str(device.get("driver_version", "")).strip()
            for device in connected
            if str(device.get("driver_version", "")).strip()
        }
    )
    service = str(payload.get("libusb0", "Unknown"))
    version_text = ", ".join(versions) if versions else "unknown"
    return usb_ok, f"driver={version_text}; libusb0={service}"


def _miiglove_running(run: Run) -> tuple[bool, str]:
    args = [
        "tasklist",
        "/FI",
        f"IMAGENAME eq {MIIGLOVE_IMAGE_NAME}",
        "/FO",
        "CSV",
        "/NH",
    ]
    try:
        completed = run(
            args,
            capture_output=True,
            text=True,
            check=False,
            shell=False,
        )
    except OSError as exc:
        return False, f"process check unavailable: {exc}"
    if completed.returncode != 0:
        detail = str(getattr(completed, "stderr", "")).strip()
        return False, f"process check failed{': ' + detail if detail else ''}"
    for row in csv.reader(str(completed.stdout).splitlines()):
        if row and row[0].casefold() == MIIGLOVE_IMAGE_NAME.casefold():
            return True, ""
    return False, ""


class MiigloveLauncher:
    def __init__(
        self,
        sdk_root: str | Path | None = None,
        *,
        environ: Mapping[str, str] | None = None,
        manifest_path: str | Path | None = None,
        run: Run = subprocess.run,
        popen: Popen = subprocess.Popen,
    ) -> None:
        self.sdk_root = resolve_sdk_root(sdk_root, environ=environ)
        self.manifest_path = manifest_path
        self._run = run
        self._popen = popen

    def _preflight(self, *, launch: bool) -> SpringVrPreflight:
        messages: list[str] = []
        try:
            fingerprint = verify_sdk(
                self.sdk_root, manifest_path=self.manifest_path
            )
            sdk_ok = True
        except ValueError as exc:
            sdk_ok = False
            fingerprint = ""
            messages.append(str(exc))

        usb_ok, driver = _check_usb(self._run)
        if not usb_ok:
            messages.append("SpringVR USB receiver VID_7651&PID_7651 is not ready")

        running, process_error = _miiglove_running(self._run)
        if process_error:
            messages.append(process_error)

        launched = False
        if launch and sdk_ok and usb_ok and not running and not process_error:
            exe = (self.sdk_root / Path(MIIGLOVE_RELATIVE_PATH)).resolve()
            try:
                self._popen([str(exe)], cwd=str(exe.parent))
            except OSError as exc:
                messages.append(f"cannot launch Miiglove: {exc}")
            else:
                launched = True
                messages.append(
                    "Miiglove launched; enable UDP in Miiglove Settings if needed"
                )
        elif running:
            messages.append("Reusing the running Miiglove process")
        elif not launch and not process_error:
            messages.append("Miiglove is not running; use an explicit launch action if needed")

        return SpringVrPreflight(
            sdk_ok=sdk_ok,
            usb_ok=usb_ok,
            driver=driver,
            miiglove_running=running,
            launched=launched,
            udp_bound=False,
            message="; ".join(messages),
            sdk_fingerprint=fingerprint,
        )

    def check(self) -> SpringVrPreflight:
        """Run SDK, USB and process checks without starting any process."""
        return self._preflight(launch=False)

    def check_and_launch(self) -> SpringVrPreflight:
        """Run preflight and launch only a verified EXE with a ready USB receiver."""
        return self._preflight(launch=True)
