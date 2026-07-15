# SpringVR Glove Teleoperation Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Add a first-class SpringVR input that launches and checks Miiglove, parses its 1093-byte UDP frames, calibrates 48 quaternion feedback into safe L20 simulation commands, and reports glove integrity.

**Architecture:** Keep the vendor-neutral JSON glove path unchanged and add focused SpringVR protocol, health, calibration, retargeting, and launcher modules. `OfficialRuntime` owns these services and publishes one immutable `SpringVrFeedback` inside each runtime snapshot; the Qt dashboard renders feedback and sends reliable `SpringVrAction` events back to the runtime.

**Tech Stack:** Python 3.10–3.12, `struct`, `socket`, `subprocess`, `hashlib`, `json`, NumPy 2.5.1, PyQt5 5.15.11, MuJoCo 3.10.0, pytest 8.4.1.

## Global Constraints

- Work only on `codex/springvr-glove-teleop`, based on `codex/l20-camera-urdf-retargeting`.
- Keep existing `manual`, `glove`, `replay`, `camera`, and `ros2` semantics unchanged; the new input name is exactly `springvr`.
- Keep `hardware_output_enabled=False`; do not create CAN, RS485, EtherCAT, or real-hand ROS2 publishers.
- Do not call `SpringVR_Comm.dll`, run an installer, automate Miiglove by screen coordinates, add Unity, or copy vendor binaries into this repository.
- Locate the SDK by explicit argument, then `SPRINGVR_SDK_ROOT`, then `D:\yezq\Spring_SDK`.
- Parse only the documented 1093-byte little-endian, pack-1 UDP format on default `0.0.0.0:7655`.
- Store user calibration under `%LOCALAPPDATA%\L20Control\springvr_calibration`, not in the repository.
- A stale valid stream at 150 ms must HOLD and disarm; data recovery must never auto-arm.
- Use test-first red-green-refactor for every production behavior.

---

## File Map

- `src/l20_official/springvr_protocol.py`: binary layout, bone names, immutable frame, decoder, quaternion normalization.
- `src/l20_official/springvr_receiver.py`: UDP socket lifecycle and decoded receive API.
- `src/l20_official/springvr_health.py`: counter continuity, FPS, staleness, rejection counts, per-bone motion and integrity.
- `src/l20_official/springvr_calibration.py`: staged sample collection, quaternion math, learned channels, JSON persistence.
- `src/l20_official/springvr_retargeting.py`: calibrated frame to `OfficialCommand20` mapping.
- `src/l20_official/springvr_launcher.py`: SDK manifest verification, Windows receiver inspection, process reuse/start.
- `src/l20_official/springvr_frames.py`: UI/runtime actions, preflight and feedback value objects.
- `config/springvr_sdk_manifest.json`: repository-owned paths, sizes and hashes for four critical SDK files.
- `src/l20_official/runtime.py`: SpringVR lifecycle, event handling, watchdog, feedback snapshots.
- `src/l20_official/frames.py`: optional `springvr` feedback field on `RuntimeSnapshot`.
- `src/l20_official/cli.py`: `springvr` GUI flags and `springvr-check`/`springvr-listen` commands.
- `src/l20_official/dashboard.py`: sixth tab, 48-row table, status cards and calibration controls.
- `src/l20_official/dashboard_model.py`: accept `springvr` as an input mode.
- `tests/official/springvr_packets.py`: deterministic packet and rotation helpers used across tests.
- `tests/official/test_springvr_protocol.py`: binary decoder and receiver tests.
- `tests/official/test_springvr_health.py`: sequence, staleness and activity integrity tests.
- `tests/official/test_springvr_calibration.py`: staged calibration, persistence and retargeting tests.
- `tests/official/test_springvr_launcher.py`: manifest, device and process tests with injected subprocess functions.
- `tests/official/test_springvr_runtime.py`: runtime events, watchdog and snapshot integration.
- `tests/official/test_dashboard_qt.py`: sixth tab and feedback rendering.
- `tests/official/test_cli_official.py`: parser and diagnostic command coverage.
- `docs/springvr-glove-teleop-usage.md`: complete Chinese operator manual.

---

### Task 1: Decode the official binary frame and receive UDP

**Files:**
- Create: `src/l20_official/springvr_protocol.py`
- Create: `src/l20_official/springvr_receiver.py`
- Create: `tests/official/springvr_packets.py`
- Create: `tests/official/test_springvr_protocol.py`

**Interfaces:**
- Consumes: standard-library `struct`, `socket`, `time`.
- Produces: `SpringVrFrame`, `decode_springvr_datagram(payload, received_at)`, `hand_bone_indices(hand)`, `SpringVrUdpReceiver.receive_once(timeout)`.

- [ ] **Step 1: Write deterministic packet helpers and failing decoder tests**

```python
# tests/official/springvr_packets.py
from __future__ import annotations
import struct

IDENTITY = (0.0, 0.0, 0.0, 1.0)

def make_springvr_packet(
    *, device_id: int = 2, command: int = 0, counter: int = 7,
    local_coordinates: bool = True,
    rotations: tuple[tuple[float, float, float, float], ...] | None = None,
) -> bytes:
    values = rotations or (IDENTITY,) * 48
    packet = bytearray(1093)
    struct.pack_into("<2sHBBB5s", packet, 0, b"\x76\x51", 1093, device_id, 1, command,
                     bytes((0, int(local_coordinates), 0, 0, 0)))
    struct.pack_into("<24f", packet, 12, *([0.0] * 24))
    struct.pack_into("<53f", packet, 108, *([0.0] * 53))
    struct.pack_into("<192f", packet, 320, *(component for q in values for component in q))
    struct.pack_into("<I", packet, 1088, counter & 0xFFFFFFFF)
    packet[1092] = 0xFF
    return bytes(packet)
```

```python
# tests/official/test_springvr_protocol.py
import socket
import pytest
from l20_official.springvr_protocol import decode_springvr_datagram, hand_bone_indices
from l20_official.springvr_receiver import SpringVrUdpReceiver
from .springvr_packets import make_springvr_packet

def test_decoder_reads_documented_1093_byte_layout() -> None:
    frame = decode_springvr_datagram(make_springvr_packet(), received_at=12.5)
    assert (frame.device_id, frame.command, frame.counter) == (2, 0, 7)
    assert frame.coordinate_space == "local"
    assert len(frame.positions) == 8 and len(frame.blendshapes) == 53
    assert len(frame.rotations) == 48 and frame.rotations[13] == (0.0, 0.0, 0.0, 1.0)
    assert hand_bone_indices("right") == (13,) + tuple(range(18, 33))

@pytest.mark.parametrize("mutation", ["short", "header", "length", "tail", "nan", "zero"])
def test_decoder_rejects_invalid_frames(mutation: str) -> None:
    packet = bytearray(make_springvr_packet())
    if mutation == "short": packet.pop()
    elif mutation == "header": packet[0] = 0
    elif mutation == "length": packet[2:4] = (12).to_bytes(2, "little")
    elif mutation == "tail": packet[-1] = 0
    elif mutation == "nan": packet[320:324] = b"\x00\x00\xc0\x7f"
    else: packet[320:336] = bytes(16)
    with pytest.raises(ValueError):
        decode_springvr_datagram(bytes(packet), received_at=0.0)

def test_udp_receiver_returns_a_decoded_frame() -> None:
    with SpringVrUdpReceiver("127.0.0.1", 0) as receiver:
        sender = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        sender.sendto(make_springvr_packet(counter=19), receiver.address)
        frame = receiver.receive_once(timeout=1.0)
        sender.close()
    assert frame.counter == 19
```

- [ ] **Step 2: Run the protocol tests and confirm RED**

Run: `\.venv\Scripts\python.exe -m pytest tests\official\test_springvr_protocol.py -q`

Expected: collection fails with `ModuleNotFoundError: No module named 'l20_official.springvr_protocol'`.

- [ ] **Step 3: Implement the exact decoder and receiver**

```python
# src/l20_official/springvr_protocol.py
from __future__ import annotations
from dataclasses import dataclass
import math
import struct

FRAME_SIZE = 1093
ROTATION_OFFSET = 320
Quaternion = tuple[float, float, float, float]
BONE_NAMES = (
    "root", "hips", "right_thigh", "right_calf", "right_foot", "left_thigh",
    "left_calf", "left_foot", "chest", "neck", "right_shoulder", "right_upper_arm",
    "right_lower_arm", "right_hand", "left_shoulder", "left_upper_arm", "left_lower_arm",
    "left_hand", "right_thumb_proximal", "right_thumb_intermediate", "right_thumb_distal",
    "right_index_proximal", "right_index_intermediate", "right_index_distal",
    "right_middle_proximal", "right_middle_intermediate", "right_middle_distal",
    "right_ring_proximal", "right_ring_intermediate", "right_ring_distal",
    "right_little_proximal", "right_little_intermediate", "right_little_distal",
    "left_thumb_proximal", "left_thumb_intermediate", "left_thumb_distal",
    "left_index_proximal", "left_index_intermediate", "left_index_distal",
    "left_middle_proximal", "left_middle_intermediate", "left_middle_distal",
    "left_ring_proximal", "left_ring_intermediate", "left_ring_distal",
    "left_little_proximal", "left_little_intermediate", "left_little_distal",
)

@dataclass(frozen=True, slots=True)
class SpringVrFrame:
    received_at: float
    device_id: int
    id_quantity: int
    command: int
    coordinate_space: str
    positions: tuple[tuple[float, float, float], ...]
    blendshapes: tuple[float, ...]
    rotations: tuple[Quaternion, ...]
    counter: int

def _quaternion(values: tuple[float, ...], index: int) -> Quaternion:
    q = tuple(float(v) for v in values[index * 4:index * 4 + 4])
    if not all(math.isfinite(v) for v in q):
        raise ValueError(f"bone {index} quaternion must be finite")
    norm = math.sqrt(sum(v * v for v in q))
    if norm < 0.5 or norm > 1.5:
        raise ValueError(f"bone {index} quaternion norm is invalid")
    return tuple(v / norm for v in q)

def hand_bone_indices(hand: str) -> tuple[int, ...]:
    if hand == "right": return (13,) + tuple(range(18, 33))
    if hand == "left": return (17,) + tuple(range(33, 48))
    raise ValueError("hand must be left or right")

def decode_springvr_datagram(payload: bytes, *, received_at: float) -> SpringVrFrame:
    if len(payload) != FRAME_SIZE: raise ValueError("SpringVR frame length must be 1093")
    if payload[:2] != b"\x76\x51": raise ValueError("SpringVR frame header is invalid")
    if struct.unpack_from("<H", payload, 2)[0] != FRAME_SIZE: raise ValueError("SpringVR declared length is invalid")
    if payload[-1] != 0xFF: raise ValueError("SpringVR frame tail is invalid")
    device_id = payload[4]
    if not 1 <= device_id <= 12: raise ValueError("SpringVR device id must be 1..12")
    position_values = struct.unpack_from("<24f", payload, 12)
    blendshapes = tuple(float(v) for v in struct.unpack_from("<53f", payload, 108))
    rotation_values = struct.unpack_from("<192f", payload, ROTATION_OFFSET)
    if not all(math.isfinite(v) for v in position_values + tuple(blendshapes)):
        raise ValueError("SpringVR numeric fields must be finite")
    positions = tuple(tuple(float(v) for v in position_values[i:i + 3]) for i in range(0, 24, 3))
    rotations = tuple(_quaternion(rotation_values, i) for i in range(48))
    return SpringVrFrame(float(received_at), device_id, payload[5], payload[6],
                         "local" if payload[8] == 1 else "world", positions, blendshapes,
                         rotations, struct.unpack_from("<I", payload, 1088)[0])
```

```python
# src/l20_official/springvr_receiver.py
from __future__ import annotations
import socket
import time
from .springvr_protocol import SpringVrFrame, decode_springvr_datagram

class SpringVrUdpReceiver:
    def __init__(self, host: str = "0.0.0.0", port: int = 7655) -> None:
        self.socket = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.socket.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self.socket.bind((host, port))
    @property
    def address(self) -> tuple[str, int]:
        host, port = self.socket.getsockname()[:2]
        return str(host), int(port)
    def receive_once(self, *, timeout: float | None = None) -> SpringVrFrame:
        self.socket.settimeout(timeout)
        payload, _sender = self.socket.recvfrom(2048)
        return decode_springvr_datagram(payload, received_at=time.monotonic())
    def close(self) -> None: self.socket.close()
    def __enter__(self) -> "SpringVrUdpReceiver": return self
    def __exit__(self, *_args: object) -> None: self.close()
```

- [ ] **Step 4: Run protocol tests and the existing glove regression**

Run: `\.venv\Scripts\python.exe -m pytest tests\official\test_springvr_protocol.py tests\official\test_glove.py -q`

Expected: all tests pass.

- [ ] **Step 5: Commit the protocol slice**

```powershell
git add src/l20_official/springvr_protocol.py src/l20_official/springvr_receiver.py tests/official/springvr_packets.py tests/official/test_springvr_protocol.py
git commit -m "feat: decode SpringVR glove frames"
```

### Task 2: Track stream health and glove completeness

**Files:**
- Create: `src/l20_official/springvr_health.py`
- Create: `tests/official/test_springvr_health.py`

**Interfaces:**
- Consumes: `SpringVrFrame`, `hand_bone_indices(hand)` from Task 1.
- Produces: `SpringVrHealthSnapshot`, `SpringVrIntegrityMonitor.accept(frame)`, `reject(reason)`, `snapshot(now)`.

- [ ] **Step 1: Write failing counter, watchdog and activity tests**

```python
from l20_official.springvr_health import SpringVrIntegrityMonitor
from l20_official.springvr_protocol import decode_springvr_datagram
from .springvr_packets import make_springvr_packet

def frame(counter: int, at: float, rotations=None):
    return decode_springvr_datagram(make_springvr_packet(counter=counter, rotations=rotations), received_at=at)

def test_health_counts_drops_and_uint32_wrap() -> None:
    monitor = SpringVrIntegrityMonitor("right")
    assert monitor.accept(frame(0xFFFFFFFE, 1.0))
    assert monitor.accept(frame(1, 1.02))
    state = monitor.snapshot(1.02)
    assert state.dropped == 2 and state.out_of_order == 0

def test_health_rejects_out_of_order_and_marks_stale_at_150_ms() -> None:
    monitor = SpringVrIntegrityMonitor("right", stale_after=0.15)
    assert monitor.accept(frame(10, 1.0))
    assert not monitor.accept(frame(9, 1.01))
    assert monitor.snapshot(1.151).stale
    assert monitor.snapshot(1.151).out_of_order == 1

def test_every_selected_bone_must_move_for_integrity() -> None:
    monitor = SpringVrIntegrityMonitor("right", motion_threshold=0.02)
    monitor.accept(frame(1, 1.0))
    moving = list(((0.0, 0.0, 0.0, 1.0),) * 48)
    for index in (13,) + tuple(range(18, 33)):
        moving[index] = (0.05, 0.0, 0.0, 0.9987492178)
    monitor.accept(frame(2, 1.02, tuple(moving)))
    assert monitor.snapshot(1.02).complete
```

- [ ] **Step 2: Run health tests and confirm RED**

Run: `\.venv\Scripts\python.exe -m pytest tests\official\test_springvr_health.py -q`

Expected: collection fails because `springvr_health` does not exist.

- [ ] **Step 3: Implement modulo counters, rolling FPS and angular motion**

Implement `SpringVrHealthSnapshot` with exact fields `fps`, `frame_age_ms`, `total`, `valid`, `rejected`, `dropped`, `out_of_order`, `stale`, `complete`, `last_counter`, `motion_ranges`, and `last_error`. Use `delta = (new-old) & 0xFFFFFFFF`; accept `1..0x7FFFFFFF`, count `delta-1` drops, and reject the complementary half-range as out of order. Compute quaternion angular distance as `2*acos(min(1, abs(dot(q0,q1))))`. Keep a 1-second deque of receive times for FPS and a 48-element maximum motion range.

```python
@dataclass(frozen=True, slots=True)
class SpringVrHealthSnapshot:
    fps: float
    frame_age_ms: float | None
    total: int
    valid: int
    rejected: int
    dropped: int
    out_of_order: int
    stale: bool
    complete: bool
    last_counter: int | None
    motion_ranges: tuple[float, ...]
    last_error: str
```

- [ ] **Step 4: Run health and protocol tests**

Run: `\.venv\Scripts\python.exe -m pytest tests\official\test_springvr_health.py tests\official\test_springvr_protocol.py -q`

Expected: all tests pass.

- [ ] **Step 5: Commit the health slice**

```powershell
git add src/l20_official/springvr_health.py tests/official/test_springvr_health.py
git commit -m "feat: monitor SpringVR stream integrity"
```

### Task 3: Calibrate quaternion channels and retarget L20

**Files:**
- Create: `src/l20_official/springvr_calibration.py`
- Create: `src/l20_official/springvr_retargeting.py`
- Create: `tests/official/test_springvr_calibration.py`

**Interfaces:**
- Consumes: normalized `SpringVrFrame`; `OfficialCommand20`; official 张开/握拳 values from `data/official_presets.json` loaded through a passed mapping.
- Produces: `CalibrationStage`, `SpringVrCalibrationSession.capture(stage, frames)`, `SpringVrCalibration.save/load`, `SpringVrRetargeter.map(frame)`.

- [ ] **Step 1: Write failing staged-calibration and mapping tests**

Create synthetic rotations with axis-angle quaternions for the right-hand indices. Assert that fewer than 20 frames, unstable open samples, or a flex span below 0.15 rad fails. Capture 30 stable open frames, 30 fist frames with 0.8 rad flexion, and 60 side frames sweeping -0.25..0.25 rad. Assert:

```python
calibration = session.finish(device_id=2, coordinate_space="local", sdk_fingerprint="abc")
command_open = SpringVrRetargeter(calibration).map(open_frame)
command_fist = SpringVrRetargeter(calibration).map(fist_frame)
assert command_open.values[0:5] == pytest.approx((255, 255, 255, 255, 255), abs=2)
assert command_fist.values[0:5] == pytest.approx((40, 0, 0, 0, 0), abs=2)
assert command_fist.values[11:15] == (255.0,) * 4
assert all(0.0 <= value <= 255.0 for value in command_fist.values)
```

Also save to `tmp_path / "device-2-right.json"`, load it, and assert equality. Flip every input quaternion sign and assert the mapped command is unchanged.

- [ ] **Step 2: Run calibration tests and confirm RED**

Run: `\.venv\Scripts\python.exe -m pytest tests\official\test_springvr_calibration.py -q`

Expected: collection fails because calibration and retargeting modules do not exist.

- [ ] **Step 3: Implement calibration math and persistence**

Use these exact immutable types:

```python
class CalibrationStage(str, Enum):
    OPEN = "open"
    FIST = "fist"
    SIDE = "side"

@dataclass(frozen=True, slots=True)
class ProjectionTerm:
    bone_index: int
    axis: tuple[float, float, float]
    weight: float

@dataclass(frozen=True, slots=True)
class CalibrationChannel:
    slot: int
    terms: tuple[ProjectionTerm, ...]
    minimum: float
    neutral: float
    maximum: float
    raw_minimum: float
    raw_neutral: float
    raw_maximum: float

@dataclass(frozen=True, slots=True)
class SpringVrCalibration:
    version: int
    device_id: int
    hand: str
    coordinate_space: str
    sdk_fingerprint: str
    open_rotations: tuple[tuple[float, float, float, float], ...]
    channels: tuple[CalibrationChannel, ...]
    quality: tuple[float, ...]
```

Implement quaternion conjugate/multiply/log with sign canonicalization. Learn flex axes from the median open-to-fist log vector; learn side axes from the largest side-motion vector after subtracting its projection on the flex axis. For slots 15–19 use equal-weight middle and distal terms. For side slots 5–10 use the observed side minimum, open neutral, and maximum; map them piecewise to raw minimum, official-open neutral, and raw maximum. Persist JSON with `allow_nan=False` and validate every loaded number.

- [ ] **Step 4: Implement the retargeter using learned projections**

For each channel, calculate the weighted dot product of `quat_log(conjugate(open[bone]) * current[bone])`. Piecewise-linear interpolate around `neutral`, clamp to `[raw_minimum, raw_maximum]`, initialize non-channel slots from the official open preset, and return `OfficialCommand20.from_values(values)`.

- [ ] **Step 5: Run calibration, protocol and official mapping tests**

Run: `\.venv\Scripts\python.exe -m pytest tests\official\test_springvr_calibration.py tests\official\test_protocol.py -q`

Expected: all tests pass.

- [ ] **Step 6: Commit calibration and retargeting**

```powershell
git add src/l20_official/springvr_calibration.py src/l20_official/springvr_retargeting.py tests/official/test_springvr_calibration.py
git commit -m "feat: calibrate SpringVR poses for L20"
```

### Task 4: Verify the SDK and launch or reuse Miiglove

**Files:**
- Create: `config/springvr_sdk_manifest.json`
- Create: `src/l20_official/springvr_frames.py`
- Create: `src/l20_official/springvr_launcher.py`
- Create: `tests/official/test_springvr_launcher.py`

**Interfaces:**
- Consumes: explicit SDK root, environment, injected `run` and `popen` callables.
- Produces: `SpringVrAction`, `SpringVrPreflight`, `SpringVrFeedback`, `resolve_sdk_root`, `verify_sdk`, `MiigloveLauncher.check_and_launch()`.

- [ ] **Step 1: Add the pinned four-file manifest and failing launcher tests**

Use the verified values:

```json
{
  "version": 1,
  "files": {
    "README.md": {"size": 13138, "sha256": "1A0FA33ADD4C93452A36F695EF8A5262CA9E1584E5F07D25879F63D06C1001BC"},
    "SpringVR_SDK_20221116_Unity2021.3.13.unitypackage": {"size": 13990076, "sha256": "E79B1AA21F5DD2129FA6F13E03641D037B49FCAB1CA487F67152BB5BCDD550D6"},
    "Miiglove.2022.11.10/Miiglove/Miiglove.2022.11.10.exe": {"size": 653824, "sha256": "C08868E9BDECABAE0C25B6DEEF3D4252D49D39C73AB82376935FC7DB672E0725"},
    "Miiglove.2022.11.10/Miiglove/Miiglove.2022.11.10_Data/Plugins/x86_64/SpringVR_Comm.dll": {"size": 214528, "sha256": "A79400806FCA421B0D9C7F3F0ECF4DDAEC83A377F151D728041DDE2564395D98"}
  }
}
```

Tests must prove explicit root beats env/default, one changed byte fails verification, an existing task-list match avoids `popen`, and a missing process launches with `shell=False` semantics via an argument list and `cwd=exe.parent`.

- [ ] **Step 2: Run launcher tests and confirm RED**

Run: `\.venv\Scripts\python.exe -m pytest tests\official\test_springvr_launcher.py -q`

Expected: collection fails because `springvr_launcher` does not exist.

- [ ] **Step 3: Implement preflight value objects and safe launcher**

```python
class SpringVrAction(str, Enum):
    LAUNCH_CHECK = "springvr_launch_check"
    CHECK_UDP = "springvr_check_udp"
    CAPTURE_OPEN = "springvr_capture_open"
    CAPTURE_FIST = "springvr_capture_fist"
    CAPTURE_SIDE = "springvr_capture_side"

@dataclass(frozen=True, slots=True)
class SpringVrPreflight:
    sdk_ok: bool
    usb_ok: bool
    driver: str
    miiglove_running: bool
    launched: bool
    udp_bound: bool
    message: str
    sdk_fingerprint: str

@dataclass(frozen=True, slots=True)
class SpringVrFeedback:
    preflight: SpringVrPreflight
    frame: SpringVrFrame | None
    health: SpringVrHealthSnapshot
    calibration_stage: str
    calibration_ready: bool
    command: OfficialCommand20
    target_q16: tuple[float, ...]
    actual_q16: tuple[float, ...]
    integrity_checks: tuple[tuple[str, bool, str], ...]
```

Implement file verification with streaming SHA-256. On Windows inspect `VID_7651&PID_7651` using a noninteractive PowerShell argument list and JSON output. Detect Miiglove with `tasklist /FI "IMAGENAME eq Miiglove.2022.11.10.exe" /FO CSV /NH`. Start only the exact manifest-verified executable with `subprocess.Popen([str(exe)], cwd=str(exe.parent))`. Never invoke an installer or use `shell=True`.

- [ ] **Step 4: Run launcher and manifest regression tests**

Run: `\.venv\Scripts\python.exe -m pytest tests\official\test_springvr_launcher.py tests\official\test_manifest.py -q`

Expected: all tests pass.

- [ ] **Step 5: Commit launcher and manifest**

```powershell
git add config/springvr_sdk_manifest.json src/l20_official/springvr_frames.py src/l20_official/springvr_launcher.py tests/official/test_springvr_launcher.py
git commit -m "feat: preflight and launch Miiglove"
```

### Task 5: Integrate SpringVR lifecycle, watchdog and CLI

**Files:**
- Modify: `src/l20_official/frames.py`
- Modify: `src/l20_official/runtime.py`
- Modify: `src/l20_official/cli.py`
- Modify: `src/l20_official/dashboard_model.py`
- Create: `tests/official/test_springvr_runtime.py`
- Modify: `tests/official/test_cli_official.py`

**Interfaces:**
- Consumes: Tasks 1–4 services; existing `ControlArbiter`, `RuntimeSnapshot`, `OfficialCommand20`.
- Produces: complete `RuntimeConfig` flags, SpringVR event handling, `RuntimeSnapshot.springvr`, `springvr-check`, `springvr-listen`.

- [ ] **Step 1: Write failing config, CLI and runtime tests**

```python
def test_springvr_config_defaults_are_official_udp_defaults() -> None:
    config = RuntimeConfig(hand="right", input="springvr")
    assert (config.springvr_host, config.springvr_port) == ("0.0.0.0", 7655)
    assert config.springvr_launch

def test_springvr_never_auto_arms_and_stale_data_disarms() -> None:
    runtime = OfficialRuntime(RuntimeConfig(hand="right", input="springvr"), springvr_receiver=fake_receiver)
    assert not runtime.arbiter.armed
    runtime._handle_safety_event(SafetyEvent.ARM, now=0.0)
    runtime._poll_springvr(now=0.0, wall_now=1.0)
    runtime._poll_springvr(now=0.2, wall_now=1.151)
    decision = runtime.arbiter.tick(0.2)
    assert decision.hold and not decision.armed

def test_snapshot_contains_raw_frame_health_and_mapped_command() -> None:
    runtime._poll_springvr(now=0.0, wall_now=1.0)
    feedback = runtime._springvr_feedback(wall_now=1.0)
    assert len(feedback.frame.rotations) == 48
    assert feedback.health.valid == 1
    assert len(feedback.command.values) == 20
```

Add CLI assertions that `gui --input springvr` accepts `--springvr-sdk-root`, host, port, device ID and `--no-springvr-launch`; `springvr-check` prints `hardware_output=false`; `springvr-listen --count 1` parses one injected packet.

- [ ] **Step 2: Run focused runtime/CLI tests and confirm RED**

Run: `\.venv\Scripts\python.exe -m pytest tests\official\test_springvr_runtime.py tests\official\test_cli_official.py -q`

Expected: failures report that `springvr` is not a valid input and SpringVR options do not exist.

- [ ] **Step 3: Extend shared snapshots and configuration**

Add `springvr: Any | None = None` as the final `RuntimeSnapshot` field. Add `springvr` to `ControlMode` and dashboard input validation. Extend `RuntimeConfig` with `springvr_sdk_root: Path | None`, `springvr_host="0.0.0.0"`, `springvr_port=7655`, `springvr_device_id: int | None`, `springvr_launch=True`, and `springvr_calibration_path: Path | None`; validate port and ID.

- [ ] **Step 4: Implement runtime ownership and reliable actions**

At SpringVR startup, verify/launch Miiglove when enabled, bind `SpringVrUdpReceiver`, load the device/hand calibration if present, and remain disarmed. `_drain_events` must branch on `SpringVrAction` before converting values to `SafetyEvent`. `_poll_springvr` drains to the latest valid frame, filters command 0 and configured device ID, updates health, captures an active calibration stage, maps only with a complete calibration, and ingests `SourceFrame(now, frame.counter, "springvr", self.config.hand, command)`. If `health.snapshot(wall_now).stale`, send `DISARM` once per stale transition. Publish `SpringVrFeedback(self.springvr_preflight, frame, health, calibration_stage.value, calibration is not None, command, target_q16, actual_q16, integrity_checks)` in each snapshot.

- [ ] **Step 5: Add CLI commands and diagnostics**

`springvr-check` runs SDK verification, PnP/process checks and prints booleans plus `hardware_output=false`. `springvr-listen` binds UDP, prints device/counter/FPS/coordinate space and exits nonzero on timeout or invalid frames. The GUI parser exposes all configuration fields, defaulting automatic launch to true only for SpringVR mode.

- [ ] **Step 6: Run runtime, arbitration and CLI tests**

Run: `\.venv\Scripts\python.exe -m pytest tests\official\test_springvr_runtime.py tests\official\test_runtime.py tests\official\test_arbitration.py tests\official\test_cli_official.py -q`

Expected: all tests pass and existing camera/manual behavior remains unchanged.

- [ ] **Step 7: Commit runtime integration**

```powershell
git add src/l20_official/frames.py src/l20_official/runtime.py src/l20_official/cli.py src/l20_official/dashboard_model.py tests/official/test_springvr_runtime.py tests/official/test_cli_official.py
git commit -m "feat: run SpringVR teleoperation safely"
```

### Task 6: Add the 48-quaternion feedback and calibration GUI

**Files:**
- Modify: `src/l20_official/dashboard.py`
- Modify: `tests/official/test_dashboard_qt.py`

**Interfaces:**
- Consumes: `RuntimeSnapshot.springvr`, `SpringVrFeedback`, `SpringVrAction`.
- Produces: sixth “数据手套” tab and reliable user actions.

- [ ] **Step 1: Write failing offscreen GUI tests**

```python
def test_dashboard_has_six_tabs_and_48_quaternion_rows() -> None:
    window = ControlStationWindow(queues(), DashboardState.initial("right", input_mode="springvr"))
    assert [window.tabs.tabText(i) for i in range(window.tabs.count())] == [
        "关节控制", "触觉传感", "原始轨迹", "遥操作与诊断", "摄像头遥操", "数据手套"
    ]
    assert window.springvr_table.rowCount() == 48
    assert window.springvr_table.columnCount() == 8

def test_springvr_buttons_publish_reliable_actions() -> None:
    channel = queues()
    window = ControlStationWindow(channel, DashboardState.initial("right", input_mode="springvr"))
    window.springvr_launch_button.click()
    assert channel.events.get_nowait() is SpringVrAction.LAUNCH_CHECK

def test_feedback_updates_connection_stats_and_all_quaternions() -> None:
    window.update_springvr(feedback)
    assert "30.0 FPS" in window.springvr_stream_status.text()
    assert window.springvr_table.item(13, 1).text() == "right_hand"
    assert window.springvr_table.item(13, 6).text() == "1.0000"
    assert "7/7" in window.springvr_integrity_status.text()
```

- [ ] **Step 2: Run Qt tests and confirm RED**

Run: `$env:QT_QPA_PLATFORM='offscreen'; \.venv\Scripts\python.exe -m pytest tests\official\test_dashboard_qt.py -q`

Expected: the tab list and SpringVR widget attributes fail.

- [ ] **Step 3: Build the SpringVR tab**

Create four group boxes: “连接与启动”, “原始姿态”, “映射反馈”, and “完整性总览”. Add launch/check/open/fist/side buttons wired to exact `SpringVrAction` enum members. Use `QTableWidget(48, 8)` columns `索引/骨骼/x/y/z/w/模长/状态`, make cells read-only, and highlight selected hand rows. Add text labels for SDK/USB/process/UDP, frame statistics, current device/command/coordinate system, calibration stage, raw20, target/actual q16 and seven integrity checks.

- [ ] **Step 4: Render snapshots without blocking the GUI**

Add `update_springvr(feedback)` that formats only the latest immutable snapshot; it must not hash files, inspect devices, start processes, or read sockets. Call it from `_consume_snapshots` when `snapshot.springvr` is present. Enable the general arm button only when `feedback.calibration_ready and feedback.health.complete and not feedback.health.stale` in SpringVR mode.

- [ ] **Step 5: Run all dashboard tests**

Run: `$env:QT_QPA_PLATFORM='offscreen'; \.venv\Scripts\python.exe -m pytest tests\official\test_dashboard_qt.py tests\official\test_dashboard_model.py -q`

Expected: all tests pass; existing camera preview tests remain green.

- [ ] **Step 6: Commit the dashboard**

```powershell
git add src/l20_official/dashboard.py tests/official/test_dashboard_qt.py
git commit -m "feat: show SpringVR pose and integrity"
```

### Task 7: Write the operator manual and run end-to-end verification

**Files:**
- Create: `docs/springvr-glove-teleop-usage.md`
- Modify: `README.md`
- Modify: `使用说明.md`
- Modify: `docs/verification.md`

**Interfaces:**
- Consumes: final CLI and GUI behavior from Tasks 1–6.
- Produces: complete Chinese operating and troubleshooting instructions.

- [ ] **Step 1: Write documentation acceptance checks**

Run this PowerShell check before writing docs:

```powershell
$manual = 'docs/springvr-glove-teleop-usage.md'
if (-not (Test-Path $manual)) { throw 'manual missing' }
$required = '一键启动','设置 → UDP','张开','握拳','侧摆','48','150 ms','SIMULATION ONLY','springvr-check','springvr-listen'
foreach ($term in $required) {
  if (-not (Select-String -Path $manual -SimpleMatch $term -Quiet)) { throw "missing $term" }
}
```

Expected: FAIL with `manual missing`.

- [ ] **Step 2: Write the complete Chinese manual and entry-point links**

Document prerequisites, SDK path precedence, one-click launch, the necessary manual Miiglove “设置 → UDP” toggle, right/left device selection, each calibration pose, arm/HOLD/E-STOP behavior, every feedback metric, seven integrity states, CLI examples, port conflicts, frame rejection, recalibration triggers, automated checks, live-device acceptance, and the simulation-only boundary. Add concise links from both top-level usage documents and add the exact verification commands to `docs/verification.md`.

- [ ] **Step 3: Run documentation checks and CLI help checks**

Run the PowerShell acceptance block from Step 1, then:

```powershell
.\.venv\Scripts\python.exe -m l20_official --help
.\.venv\Scripts\python.exe -m l20_official springvr-check --help
.\.venv\Scripts\python.exe -m l20_official springvr-listen --help
```

Expected: all commands exit 0 and show the documented options.

- [ ] **Step 4: Run focused SpringVR verification**

Run:

```powershell
$env:QT_QPA_PLATFORM='offscreen'
.\.venv\Scripts\python.exe -m pytest tests\official\test_springvr_protocol.py tests\official\test_springvr_health.py tests\official\test_springvr_calibration.py tests\official\test_springvr_launcher.py tests\official\test_springvr_runtime.py tests\official\test_dashboard_qt.py tests\official\test_cli_official.py -q
```

Expected: all SpringVR protocol, health, calibration, launcher, runtime, Qt and CLI tests pass.

- [ ] **Step 5: Run full repository verification**

Run:

```powershell
$env:QT_QPA_PLATFORM='offscreen'
.\.venv\Scripts\python.exe -m pytest -q
.\.venv\Scripts\python.exe -m l20_official validate --hand both
git diff --check
git status --short
```

Expected: pytest reports zero failures; both hands validate with `hardware_output=false`; `git diff --check` is silent; status lists only intended documentation changes before the final commit.

- [ ] **Step 6: Record the hardware-validation boundary**

Run `springvr-check` without changing driver or device state. If the receiver is absent, record the actual `usb_ok=false` result in the delivery report and keep the live-device checklist in the manual. Do not claim live glove acquisition until a valid hardware frame is observed.

- [ ] **Step 7: Commit documentation**

```powershell
git add docs/springvr-glove-teleop-usage.md README.md 使用说明.md docs/verification.md
git commit -m "docs: add SpringVR glove operation manual"
```

---

## Plan Self-Review Record

- Spec coverage: Tasks 1–7 cover protocol, SDK checks, one-click launch, guided calibration, all 48 quaternions, L20 mapping, seven-part integrity, watchdog, GUI, CLI, tests and the operator manual.
- Scope: the plan remains one cohesive SpringVR-to-L20-simulation feature and does not add real hardware output or undocumented DLL calls.
- Type consistency: `SpringVrFrame`, `SpringVrHealthSnapshot`, `SpringVrCalibration`, `SpringVrPreflight`, `SpringVrFeedback`, and `SpringVrAction` are introduced before their runtime and GUI consumers.
- Hardware honesty: automated packet and software-chain verification is separate from live-device acceptance, which requires an attached receiver and valid UDP frames.
