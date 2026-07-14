# L20 Camera Dex-Retargeting Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Add a camera/MediaPipe/dex-retargeting input that drives the official L20 URDF in the existing MuJoCo platform and displays the annotated live hand skeleton in a fifth Qt tab.

**Architecture:** Native Windows owns camera capture, MediaPipe and Qt/MuJoCo, while one long-lived WSL Ubuntu subprocess owns Pinocchio and dex-retargeting. A spawned camera worker exchanges latest-only typed frames with the runtime; newline-delimited JSON connects that worker to WSL, and named q16 results enter the existing mapper, arbiter, watchdog and smoother.

**Tech Stack:** Python 3.10–3.12, MuJoCo 3.10.0, PyQt5 5.15.11, MediaPipe 0.10.35, OpenCV 4.13.0.92, WSL Ubuntu 22.04/Python 3.10, dex-retargeting 0.5.0, Pinocchio `pin` 4.1.0, PyTorch 2.13.0, pytest 8.4.1.

## Global Constraints

- Preserve branch `codex/official-l20-teleop-sensors` and all manual, replay, tactile, UDP glove and optional ROS2 behaviors.
- Use official LinkerHand left/right L20 URDF assets already pinned in this repository; do not substitute a generic hand.
- Pin `dex-retargeting` source commit `3f56141bc8bd2760d5e452e382937269554ebb21` and package version `0.5.0`.
- Pin native camera dependencies to `mediapipe==0.10.35` and `opencv-contrib-python==4.13.0.92` in an optional `camera` extra.
- Pin WSL packages to `dex_retargeting==0.5.0`, `torch==2.13.0`, `pin==4.1.0` and `nlopt==2.10.0`.
- Verify the MediaPipe model is exactly 7,819,105 bytes with SHA-256 `fbc2a30080c3c557093b5ddfc334698132eb341044ccee322ccf8bcf3607cde1`.
- Control only the 16 independent finger joints by exact names; allow the official URDF mimic metadata to expand the five dependent joints.
- Never apply camera wrist translation or rotation to the fixed L20 `base_link`.
- Keep camera and retarget queues at size one, reject out-of-order data, and use the existing 30 Hz publication, 150 ms watchdog and 600 raw-unit/s smoother.
- A wrong hand, missing landmarks, malformed/non-finite optimizer output, timeout or subprocess exit must HOLD and DISARM; recovery never automatically re-arms.
- Keep `HARDWARE OUTPUT DISABLED`; no CAN, ROS2 hardware publisher or physical hand API is added.
- Do not open an OpenCV display window; the Qt dashboard owns the annotated camera display and process shutdown.

## File Map

### New production files

- `src/l20_official/camera_frames.py`: immutable, validated numpy-bearing camera and retarget transport records.
- `src/l20_official/camera_capture.py`: OpenCV camera/video lifecycle and latest-frame acquisition.
- `src/l20_official/hand_landmarker.py`: optional MediaPipe Tasks adapter, handedness selection and upstream-compatible MANO normalization.
- `src/l20_official/camera_overlay.py`: deterministic 21-point/20-bone RGB overlay renderer.
- `src/l20_official/dex_service.py`: Windows WSL subprocess client and strict JSONL protocol validation.
- `src/l20_official/wsl_retarget_service.py`: Linux dex-retargeting server and configuration validation.
- `src/l20_official/camera_teleop.py`: spawned worker, latest-only pipeline and named q16-to-command20 conversion.
- `config/dex_l20_left.yaml`: left official L20 vector retarget configuration.
- `config/dex_l20_right.yaml`: right official L20 vector retarget configuration.
- `config/camera_assets.json`: model source, byte count and digest manifest.
- `data/camera_landmarks_sample.jsonl`: deterministic 21x3 right/left landmark acceptance fixture.
- `scripts/setup_camera_wsl.ps1`: repeatable WSL venv and model setup/validation.
- `docs/camera-dex-retargeting-usage.md`: concise installation, operation, diagnostics and safety guide.

### Modified production files

- `src/l20_official/frames.py`: add `ControlMode.CAMERA` and camera display data to `RuntimeSnapshot`.
- `src/l20_official/arbitration.py`: give CAMERA the same arm/watchdog semantics as GLOVE/ROS2.
- `src/l20_official/runtime.py`: own camera worker queues/lifecycle and feed only validated results into arbitration.
- `src/l20_official/dashboard.py`: add the fifth camera tab and render image/status without OpenCV GUI calls.
- `src/l20_official/cli.py`: add camera flags, `camera-validate`, and finite `camera-smoke`.
- `pyproject.toml`: add optional camera dependencies and package YAML/model metadata.
- `README.md`: link the camera workflow while preserving existing quick starts.

### New tests

- `tests/official/test_camera_frames.py`
- `tests/official/test_camera_capture.py`
- `tests/official/test_hand_landmarker.py`
- `tests/official/test_camera_overlay.py`
- `tests/official/test_dex_service.py`
- `tests/official/test_wsl_retarget_service.py`
- `tests/official/test_camera_teleop.py`
- `tests/official/test_camera_cli.py`

---

### Task 1: Typed camera records and CAMERA safety semantics

**Files:**
- Create: `src/l20_official/camera_frames.py`
- Modify: `src/l20_official/frames.py`
- Modify: `src/l20_official/arbitration.py`
- Create: `tests/official/test_camera_frames.py`
- Modify: `tests/official/test_arbitration.py`

**Interfaces:**
- Consumes: `OfficialCommand20` from `l20_official.protocol`.
- Produces: `CameraImageFrame`, `HandLandmarkFrame`, `DexRetargetResult`, `CameraDiagnostics`, `CameraDisplayFrame`; `ControlMode.CAMERA`; `RuntimeSnapshot.camera`.

- [ ] **Step 1: Write failing frame validation tests**

```python
def test_hand_frame_copies_and_freezes_exact_shapes() -> None:
    image = np.zeros((8, 12, 3), dtype=np.uint8)
    image_points = np.zeros((21, 2), dtype=np.float32)
    mano = np.zeros((21, 3), dtype=np.float32)
    frame = HandLandmarkFrame(1.0, 4, "right", 0.9, image, image_points, mano)
    image[0, 0] = 255
    assert frame.image_rgb.flags.writeable is False
    assert frame.image_rgb[0, 0].tolist() == [0, 0, 0]
    with pytest.raises(ValueError, match="21x3"):
        HandLandmarkFrame(1.0, 4, "right", 0.9, image, image_points, np.zeros((20, 3)))


def test_retarget_result_requires_exact_named_q16() -> None:
    names = tuple(SDK_URDF_JOINT_TO_SLOT)
    result = DexRetargetResult(2.0, 7, "right", dict.fromkeys(names, 0.1), 12.0)
    assert tuple(result.q16) == names
    with pytest.raises(ValueError, match="exact q16"):
        DexRetargetResult(2.0, 7, "right", {names[0]: 0.1}, 12.0)
```

- [ ] **Step 2: Run the frame tests and confirm the missing module failure**

Run: `./.venv/Scripts/python.exe -m pytest tests/official/test_camera_frames.py -v`

Expected: collection fails with `ModuleNotFoundError: No module named 'l20_official.camera_frames'`.

- [ ] **Step 3: Implement immutable validated records**

```python
def _frozen_array(value: object, shape: tuple[int, ...], dtype: np.dtype) -> np.ndarray:
    array = np.array(value, dtype=dtype, copy=True)
    if array.shape != shape or not np.isfinite(array).all():
        raise ValueError(f"array must be finite with shape {'x'.join(map(str, shape))}")
    array.setflags(write=False)
    return array


@dataclass(frozen=True, slots=True)
class HandLandmarkFrame:
    timestamp: float
    sequence: int
    hand: str
    confidence: float
    image_rgb: np.ndarray
    image_landmarks: np.ndarray
    mano_landmarks: np.ndarray

    def __post_init__(self) -> None:
        if self.hand not in {"left", "right"} or self.sequence < 0:
            raise ValueError("invalid hand landmark identity")
        object.__setattr__(self, "image_rgb", _frozen_image(self.image_rgb))
        object.__setattr__(self, "image_landmarks", _frozen_array(self.image_landmarks, (21, 2), np.float32))
        object.__setattr__(self, "mano_landmarks", _frozen_array(self.mano_landmarks, (21, 3), np.float32))
```

Also define all records from the interface list, validate finite timestamps/confidence/latency, and validate `DexRetargetResult.q16` against `tuple(SDK_URDF_JOINT_TO_SLOT)` with finite float values.

- [ ] **Step 4: Add CAMERA arbitration tests before modifying arbitration**

```python
def test_camera_requires_arm_and_disarms_after_150ms() -> None:
    arbiter = ControlArbiter(command(), watchdog_seconds=0.150)
    arbiter.select_mode(ControlMode.CAMERA, now=0.0)
    assert not arbiter.ingest(frame(source="camera", timestamp=0.01, sequence=1))
    arbiter.arm(now=0.01)
    assert arbiter.ingest(frame(source="camera", timestamp=0.02, sequence=2))
    decision = arbiter.tick(0.171)
    assert decision.hold and not decision.armed
```

- [ ] **Step 5: Add CAMERA to the enum and shared guarded-mode predicate**

```python
class ControlMode(str, Enum):
    MANUAL = "manual"
    PRESET = "preset"
    CSV = "csv"
    GLOVE = "glove"
    CAMERA = "camera"
    ROS2 = "ros2"


WATCHDOG_MODES = frozenset({ControlMode.GLOVE, ControlMode.CAMERA, ControlMode.ROS2})
```

Use `WATCHDOG_MODES` in both `ingest()` and `tick()`, and add `camera: Any | None = None` as the fourth backward-compatible `RuntimeSnapshot` field.

- [ ] **Step 6: Run focused tests and commit**

Run: `./.venv/Scripts/python.exe -m pytest tests/official/test_camera_frames.py tests/official/test_arbitration.py -v`

Expected: all tests pass.

```powershell
git add src/l20_official/camera_frames.py src/l20_official/frames.py src/l20_official/arbitration.py tests/official/test_camera_frames.py tests/official/test_arbitration.py
git commit -m "feat: add camera control frames and watchdog mode"
```

### Task 2: MediaPipe assets, handedness and coordinate normalization

**Files:**
- Create: `src/l20_official/hand_landmarker.py`
- Create: `config/camera_assets.json`
- Create: `tests/official/test_hand_landmarker.py`

**Interfaces:**
- Consumes: `CameraImageFrame`, MediaPipe Tasks result objects, configured robot hand.
- Produces: `verify_hand_model(path: Path) -> None`; `normalize_to_mano(world: np.ndarray, hand: str) -> np.ndarray`; `MediaPipeHandAdapter.process(frame) -> HandLandmarkFrame | None` and `last_observation` for wrong-hand display diagnostics.

- [ ] **Step 1: Write failing digest, transform and handedness tests**

```python
def test_model_manifest_rejects_wrong_digest(tmp_path: Path) -> None:
    model = tmp_path / "hand_landmarker.task"
    model.write_bytes(b"not-the-model")
    with pytest.raises(ValueError, match="SHA-256"):
        verify_hand_model(model)


def test_normalization_matches_upstream_operator_to_mano_matrices() -> None:
    world = np.arange(63, dtype=np.float32).reshape(21, 3) / 100.0
    right = normalize_to_mano(world, "right")
    left = normalize_to_mano(world, "left")
    assert np.allclose(right[0], 0.0)
    wrist = estimate_wrist_frame(world - world[0])
    assert np.allclose(right, (world - world[0]) @ wrist @ OPERATOR2MANO_RIGHT)
    assert np.allclose(left, (world - world[0]) @ wrist @ OPERATOR2MANO_LEFT)


def test_wrong_handedness_is_visible_but_not_returned(fake_result) -> None:
    adapter = MediaPipeHandAdapter("right", fake_landmarker(fake_result(hand="Left")))
    assert adapter.process(camera_frame()) is None
    assert adapter.last_observation.hand == "left"
```

- [ ] **Step 2: Run tests and confirm missing implementation**

Run: `./.venv/Scripts/python.exe -m pytest tests/official/test_hand_landmarker.py -v`

Expected: collection fails because `l20_official.hand_landmarker` does not exist.

- [ ] **Step 3: Add the exact asset manifest and verifier**

```json
{
  "hand_landmarker": {
    "url": "https://storage.googleapis.com/mediapipe-models/hand_landmarker/hand_landmarker/float16/1/hand_landmarker.task",
    "size": 7819105,
    "sha256": "fbc2a30080c3c557093b5ddfc334698132eb341044ccee322ccf8bcf3607cde1"
  }
}
```

```python
def verify_hand_model(path: Path) -> None:
    expected = load_asset_manifest()["hand_landmarker"]
    if path.stat().st_size != expected["size"]:
        raise ValueError("MediaPipe model byte count mismatch")
    digest = hashlib.sha256(path.read_bytes()).hexdigest()
    if digest != expected["sha256"]:
        raise ValueError("MediaPipe model SHA-256 mismatch")
```

- [ ] **Step 4: Implement optional imports and deterministic normalization**

```python
OPERATOR2MANO_RIGHT = np.array(((0, 0, -1), (-1, 0, 0), (0, 1, 0)), dtype=np.float32)
OPERATOR2MANO_LEFT = np.array(((0, 0, -1), (1, 0, 0), (0, -1, 0)), dtype=np.float32)


def normalize_to_mano(world: np.ndarray, hand: str) -> np.ndarray:
    points = np.asarray(world, dtype=np.float32)
    if points.shape != (21, 3) or not np.isfinite(points).all():
        raise ValueError("world landmarks must be finite 21x3")
    relative = points - points[0]
    wrist = estimate_wrist_frame(relative)
    matrix = OPERATOR2MANO_RIGHT if hand == "right" else OPERATOR2MANO_LEFT
    return relative @ wrist @ matrix
```

Implement `estimate_wrist_frame()` exactly as the pinned upstream `SingleHandDetector`: use wrist/index-MCP/middle-MCP points `[0, 5, 9]`, fit the palm normal with SVD, Gram–Schmidt the wrist-to-middle vector, and orient the cross product toward index from middle. Reject a degenerate palm instead of emitting NaNs. Import `mediapipe` only inside `create_landmarker()`. Use `RunningMode.VIDEO`, `num_hands=2`, and a strictly increasing millisecond timestamp. Mirror the RGB image once before inference/display so MediaPipe Tasks handedness follows its selfie-image convention; convert category labels to lowercase, choose the highest-confidence matching hand, and retain a nonmatching observation only for display. Convert normalized image coordinates to pixel `(21, 2)` positions after the mirror.

- [ ] **Step 5: Run focused tests and commit**

Run: `./.venv/Scripts/python.exe -m pytest tests/official/test_hand_landmarker.py -v`

Expected: all tests pass without requiring MediaPipe for fake-landmarker tests.

```powershell
git add src/l20_official/hand_landmarker.py config/camera_assets.json tests/official/test_hand_landmarker.py
git commit -m "feat: add MediaPipe hand landmark adapter"
```

### Task 3: Latest-only capture and skeleton overlay

**Files:**
- Create: `src/l20_official/camera_capture.py`
- Create: `src/l20_official/camera_overlay.py`
- Create: `tests/official/test_camera_capture.py`
- Create: `tests/official/test_camera_overlay.py`

**Interfaces:**
- Consumes: integer camera index or video `Path`, OpenCV-compatible capture object, `HandLandmarkFrame`.
- Produces: context-managed `CameraCapture.read() -> CameraImageFrame | None`; `HAND_CONNECTIONS`; `draw_hand_overlay(frame, status) -> np.ndarray`.

- [ ] **Step 1: Write failing capture lifecycle and overload tests**

```python
def test_capture_converts_bgr_to_rgb_and_releases(fake_capture) -> None:
    source = CameraCapture(0, capture_factory=lambda _source: fake_capture)
    with source:
        frame = source.read(timestamp=3.0)
    assert frame.sequence == 0
    assert frame.image_rgb[0, 0].tolist() == [30, 20, 10]
    assert fake_capture.released


def test_latest_put_replaces_old_value() -> None:
    channel = Queue(maxsize=1)
    publish_latest(channel, "old")
    publish_latest(channel, "new")
    assert channel.get_nowait() == "new"
```

- [ ] **Step 2: Write failing exact skeleton rendering test**

```python
def test_overlay_draws_all_points_and_connections(monkeypatch, landmark_frame) -> None:
    calls = {"circle": 0, "line": 0}
    monkeypatch.setattr(cv2, "circle", lambda image, *args, **kwargs: calls.__setitem__("circle", calls["circle"] + 1) or image)
    monkeypatch.setattr(cv2, "line", lambda image, *args, **kwargs: calls.__setitem__("line", calls["line"] + 1) or image)
    draw_hand_overlay(landmark_frame, "TRACKING")
    assert calls == {"circle": 21, "line": 20}
```

- [ ] **Step 3: Run both files and confirm missing modules**

Run: `./.venv/Scripts/python.exe -m pytest tests/official/test_camera_capture.py tests/official/test_camera_overlay.py -v`

Expected: collection fails for both new modules.

- [ ] **Step 4: Implement capture with bounded failures and video EOF**

```python
class CameraCapture:
    def read(self, *, timestamp: float) -> CameraImageFrame | None:
        ok, bgr = self._capture.read()
        if not ok:
            self._failures += 1
            if self._video or self._failures >= self.max_failures:
                return None
            return self.read(timestamp=timestamp)
        self._failures = 0
        rgb = np.ascontiguousarray(bgr[:, :, ::-1])
        frame = CameraImageFrame(timestamp, self._sequence, self.description, rgb)
        self._sequence += 1
        return frame
```

Reject unopened sources in `__enter__`, cap camera retries at three, set requested width/height/FPS when supplied, and make `close()` idempotent.

- [ ] **Step 5: Implement the standard 20 MediaPipe bones and overlay**

```python
HAND_CONNECTIONS = (
    (0, 1), (1, 2), (2, 3), (3, 4),
    (0, 5), (5, 6), (6, 7), (7, 8),
    (5, 9), (9, 10), (10, 11), (11, 12),
    (9, 13), (13, 14), (14, 15), (15, 16),
    (13, 17), (17, 18), (18, 19), (19, 20),
)
```

Copy the source image, draw green lines then red points and a status label, and return RGB without calling `imshow`, `waitKey`, or creating any Qt object.

- [ ] **Step 6: Run tests and commit**

Run: `./.venv/Scripts/python.exe -m pytest tests/official/test_camera_capture.py tests/official/test_camera_overlay.py -v`

Expected: all tests pass.

```powershell
git add src/l20_official/camera_capture.py src/l20_official/camera_overlay.py tests/official/test_camera_capture.py tests/official/test_camera_overlay.py
git commit -m "feat: add bounded camera capture and skeleton overlay"
```

### Task 4: Official L20 vector configs and Linux retarget server

**Files:**
- Create: `config/dex_l20_left.yaml`
- Create: `config/dex_l20_right.yaml`
- Create: `src/l20_official/wsl_retarget_service.py`
- Create: `data/camera_landmarks_sample.jsonl`
- Create: `tests/official/test_wsl_retarget_service.py`

**Interfaces:**
- Consumes: JSONL messages `{type, sequence, timestamp, hand, landmarks}`, official URDF and dex-retargeting `RetargetingConfig`.
- Produces: `validate_config(hand, project_root) -> dict`; stdout `ready`, `result`, and `error` protocol messages; named q16 only.

- [ ] **Step 1: Write failing static config tests**

```python
def test_each_config_targets_exact_official_q16() -> None:
    for hand in ("left", "right"):
        config = load_vector_config(hand, PROJECT_ROOT)
        assert set(config["target_joint_names"]) == set(SDK_URDF_JOINT_TO_SLOT)
        assert np.asarray(config["target_link_human_indices"]).shape == (2, 10)
        assert config["type"] == "vector"


def test_protocol_rejects_nonfinite_landmarks() -> None:
    request = valid_request()
    request["landmarks"][4][2] = float("nan")
    with pytest.raises(ProtocolError, match="finite 21x3"):
        parse_request(request)
```

- [ ] **Step 2: Run tests and confirm absent configs/server**

Run: `./.venv/Scripts/python.exe -m pytest tests/official/test_wsl_retarget_service.py -v`

Expected: collection fails because the service module is absent.

- [ ] **Step 3: Create mirrored official L20 vector YAML files**

```yaml
retargeting:
  type: vector
  urdf_path: assets/l20/right/linker_hand_l20_right.urdf
  target_joint_names: [thumb_joint0, thumb_joint1, thumb_joint2, thumb_joint3, index_joint0, index_joint1, index_joint2, middle_joint0, middle_joint1, middle_joint2, ring_joint0, ring_joint1, ring_joint2, little_joint0, little_joint1, little_joint2]
  target_origin_link_names: [thumb_link0, thumb_link2, index_link0, index_link1, middle_link0, middle_link1, ring_link0, ring_link1, little_link0, little_link1]
  target_task_link_names: [thumb_link5, thumb_link5, index_link4, index_link4, middle_link4, middle_link4, ring_link4, ring_link4, little_link4, little_link4]
  target_link_human_indices: [[1, 2, 5, 6, 9, 10, 13, 14, 17, 18], [4, 4, 8, 8, 12, 12, 16, 16, 20, 20]]
  scaling_factor: 1.0
  low_pass_alpha: 0.2
```

Create the left file with only `urdf_path` changed to the official left URDF. The server performs exact link and independent-joint checks before constructing the optimizer.

- [ ] **Step 4: Implement strict request parsing and dex-retarget call**

```python
def retarget_once(service: RetargetingService, request: dict[str, object]) -> dict[str, object]:
    sequence, timestamp, hand, landmarks = parse_request(request)
    indices = service.optimizer.target_link_human_indices
    reference = landmarks[indices[1]] - landmarks[indices[0]]
    qpos = service.retargeting.retarget(reference)
    named = {name: float(qpos[service.joint_names.index(name)]) for name in service.target_joint_names}
    if set(named) != set(SDK_URDF_JOINT_TO_SLOT) or not np.isfinite(tuple(named.values())).all():
        raise ProtocolError("optimizer did not return finite exact q16")
    return {"type": "result", "sequence": sequence, "timestamp": timestamp, "hand": hand, "q16": named}
```

Keep all diagnostics on stderr. Write exactly one compact JSON object per stdout line and flush after `ready`, every `result`, and every recoverable `error`. `--validate --hand both` loads URDFs/configs and exits without reading stdin.

- [ ] **Step 5: Add a deterministic open-hand and fist JSONL fixture**

```json
{"sequence":0,"timestamp":0.0,"hand":"right","landmarks":[[0.0,0.0,0.0],[-0.025,-0.005,0.0],[-0.04,-0.015,0.0],[-0.052,-0.025,0.0],[-0.062,-0.035,0.0],[-0.025,-0.045,0.0],[-0.025,-0.075,0.0],[-0.025,-0.1,0.0],[-0.025,-0.125,0.0],[0.0,-0.05,0.0],[0.0,-0.085,0.0],[0.0,-0.115,0.0],[0.0,-0.145,0.0],[0.022,-0.047,0.0],[0.022,-0.08,0.0],[0.022,-0.108,0.0],[0.022,-0.135,0.0],[0.042,-0.04,0.0],[0.045,-0.068,0.0],[0.048,-0.092,0.0],[0.05,-0.115,0.0]]}
```

Add a second right-hand curled frame and mirrored-x left-hand pair, each with increasing sequence/timestamp.

- [ ] **Step 6: Run static tests and commit**

Run: `./.venv/Scripts/python.exe -m pytest tests/official/test_wsl_retarget_service.py -v`

Expected: all dependency-free parser/config tests pass; integration tests marked `wsl_camera` skip when the isolated WSL venv is absent.

```powershell
git add config/dex_l20_left.yaml config/dex_l20_right.yaml src/l20_official/wsl_retarget_service.py data/camera_landmarks_sample.jsonl tests/official/test_wsl_retarget_service.py
git commit -m "feat: add official L20 dex-retargeting service"
```

### Task 5: Windows-to-WSL JSONL client

**Files:**
- Create: `src/l20_official/dex_service.py`
- Create: `tests/official/test_dex_service.py`

**Interfaces:**
- Consumes: `HandLandmarkFrame`, `subprocess.Popen` pipes, project root and selected hand.
- Produces: context-managed `DexRetargetClient.start()`, `request(frame)`, `poll_latest(now) -> DexRetargetResult | None`, `healthy`, `last_error`, `close()`.

- [ ] **Step 1: Write failing fake-process protocol tests**

```python
def test_client_accepts_ready_and_latest_matching_result(fake_process) -> None:
    fake_process.stdout.feed('{"type":"ready","hand":"right"}\n')
    client = DexRetargetClient("right", popen=lambda *a, **k: fake_process)
    client.start(timeout=0.1)
    client.request(hand_frame(sequence=3))
    fake_process.stdout.feed(json.dumps(result_message(sequence=3)) + "\n")
    result = eventually(lambda: client.poll_latest(now=2.0))
    assert result.sequence == 3
    assert set(result.q16) == set(SDK_URDF_JOINT_TO_SLOT)


def test_client_rejects_stale_malformed_and_nonfinite_output(fake_process) -> None:
    client = started_client(fake_process)
    fake_process.stdout.feed('{"type":"result","sequence":1,"timestamp":1,"hand":"right","q16":{}}\n')
    assert eventually(lambda: client.last_error) == "optimizer result must contain exact q16"
    assert client.poll_latest(now=2.0) is None
```

- [ ] **Step 2: Run tests and confirm missing client**

Run: `./.venv/Scripts/python.exe -m pytest tests/official/test_dex_service.py -v`

Expected: collection fails for `l20_official.dex_service`.

- [ ] **Step 3: Implement argument-safe WSL launch and reader threads**

```python
def build_wsl_command(hand: str, root: Path) -> list[str]:
    linux_root = windows_to_wsl_path(root)
    return [
        "wsl.exe", "-d", "Ubuntu-22.04", "--cd", linux_root,
        "./.wsl-camera/bin/python", "-m", "l20_official.wsl_retarget_service",
        "--hand", hand,
    ]
```

Launch with `text=True`, UTF-8, line buffering and no shell. One daemon reader parses stdout into a size-one queue; a second reader stores at most the latest 40 stderr lines. `start()` requires a matching `ready` message before its timeout.

- [ ] **Step 4: Implement sequencing, expiry and cleanup**

```python
def poll_latest(self, *, now: float) -> DexRetargetResult | None:
    message = drain_latest(self._results)
    if message is None:
        return None
    result = parse_result(message)
    if result.sequence <= self._last_result_sequence or result.timestamp <= self._last_result_timestamp:
        self.last_error = "stale optimizer result"
        return None
    if now - result.timestamp > self.timeout_seconds:
        self.last_error = "optimizer result timed out"
        return None
    self._last_result_sequence = result.sequence
    self._last_result_timestamp = result.timestamp
    return result
```

On close: close stdin, wait up to one second, terminate, then kill only if still alive; join both reader threads and make repeated close calls safe.

- [ ] **Step 5: Run tests and commit**

Run: `./.venv/Scripts/python.exe -m pytest tests/official/test_dex_service.py -v`

Expected: startup, message, stale, malformed, timeout, stderr and cleanup cases all pass.

```powershell
git add src/l20_official/dex_service.py tests/official/test_dex_service.py
git commit -m "feat: add supervised WSL retarget client"
```

### Task 6: Spawned camera teleoperation worker

**Files:**
- Create: `src/l20_official/camera_teleop.py`
- Create: `tests/official/test_camera_teleop.py`

**Interfaces:**
- Consumes: `CameraCapture`, `MediaPipeHandAdapter`, `DexRetargetClient`, `OfficialL20Mapper` and a stop event.
- Produces: `CameraWorkerConfig`; `CameraWorkerUpdate(command_frame, display, diagnostics, fatal)`; `run_camera_worker(config, output_queue, stop_event) -> None`.

- [ ] **Step 1: Write failing full fake-pipeline tests**

```python
def test_worker_maps_named_q16_and_keeps_only_latest(fake_components) -> None:
    output = Queue(maxsize=1)
    run_camera_worker(fake_components.config(frames=3), output, fake_components.stop_after(3))
    update = output.get_nowait()
    assert update.command_frame.source == "camera"
    expected = OfficialL20Mapper.for_hand("right").to_command20(fake_components.q16)
    assert update.command_frame.command == expected
    assert update.display.image_landmarks.shape == (21, 2)


def test_wrong_hand_or_optimizer_failure_never_emits_command(fake_components) -> None:
    update = run_one(fake_components.with_wrong_hand())
    assert update.command_frame is None
    assert update.diagnostics.status == "WRONG_HAND"
    update = run_one(fake_components.with_optimizer_error("pin exited"))
    assert update.command_frame is None and update.fatal == "pin exited"
```

- [ ] **Step 2: Run tests and confirm missing worker**

Run: `./.venv/Scripts/python.exe -m pytest tests/official/test_camera_teleop.py -v`

Expected: collection fails for `l20_official.camera_teleop`.

- [ ] **Step 3: Implement the latest-only worker loop**

```python
def process_once(components: CameraComponents, now: float) -> CameraWorkerUpdate:
    image = components.capture.read(timestamp=now)
    if image is None:
        return CameraWorkerUpdate(None, None, diagnostics("CAMERA_EOF"), "camera source ended")
    hand = components.landmarker.process(image)
    if hand is None:
        display = display_from_observation(components.landmarker.last_observation, "WRONG_HAND_OR_LOST")
        return CameraWorkerUpdate(None, display, diagnostics("NO_CONTROL"), None)
    components.dex.request(hand)
    result = components.dex.poll_latest(now=now)
    command_frame = None
    if result is not None:
        command = components.mapper.to_command20(result.q16)
        command_frame = SourceFrame(result.timestamp, result.sequence, "camera", result.hand, command)
    return CameraWorkerUpdate(command_frame, display_from_hand(hand), measured_diagnostics(now), None)
```

The worker constructs all native camera/MediaPipe/WSL resources inside the spawned child, emits only serializable records through `publish_latest`, caps capture at 30 FPS, and closes dex, landmarker and capture in reverse order in `finally`.

- [ ] **Step 4: Run tests and commit**

Run: `./.venv/Scripts/python.exe -m pytest tests/official/test_camera_teleop.py -v`

Expected: all fake-pipeline, overload, wrong-hand, latency and cleanup tests pass.

```powershell
git add src/l20_official/camera_teleop.py tests/official/test_camera_teleop.py
git commit -m "feat: add isolated camera teleoperation worker"
```

### Task 7: Runtime ownership and fail-safe integration

**Files:**
- Modify: `src/l20_official/runtime.py`
- Modify: `tests/official/test_runtime.py`

**Interfaces:**
- Consumes: `CameraWorkerConfig`, `CameraWorkerUpdate`, `ControlMode.CAMERA`.
- Produces: `RuntimeConfig.camera`, `camera_model`, `camera_width`, `camera_height`; supervised camera process; camera data in `RuntimeSnapshot`.

- [ ] **Step 1: Write failing runtime configuration and watchdog tests**

```python
def test_camera_runtime_polls_worker_and_reaps_process(fake_camera_target) -> None:
    runtime = OfficialRuntime(
        RuntimeConfig(hand="right", input="camera", camera="0", real_time=False),
        camera_target=fake_camera_target,
    )
    result = runtime.run(max_frames=20)
    assert result.frames == 20
    assert result.camera_alive is False
    assert result.hardware_output_enabled is False


def test_camera_loss_holds_and_disarms_within_150ms(fake_camera_once) -> None:
    runtime = OfficialRuntime(RuntimeConfig(input="camera", camera="0"), camera_target=fake_camera_once)
    result = runtime.run(max_frames=100)
    assert result.hold
    assert not result.armed
```

- [ ] **Step 2: Run tests and verify `camera` is rejected initially**

Run: `./.venv/Scripts/python.exe -m pytest tests/official/test_runtime.py -v`

Expected: new tests fail because `RuntimeConfig.input` rejects `camera` and the constructor lacks `camera_target`.

- [ ] **Step 3: Add runtime configuration and lifecycle**

```python
@dataclass(frozen=True, slots=True)
class RuntimeConfig:
    # existing fields stay unchanged
    camera: str = "0"
    camera_model: Path | None = None
    camera_width: int = 1280
    camera_height: int = 720


def _start_camera(self) -> None:
    if self.config.input != "camera":
        return
    self.camera_process = self._context.Process(
        target=self.camera_target,
        args=(self.camera_config, self.camera_queue, self.camera_stop),
        name="l20-camera-teleop",
    )
    self.camera_process.start()
```

Map `input="camera"` to `ControlMode.CAMERA`. Unlike the old glove behavior, leave CAMERA disarmed until the dashboard/user sends ARM. Poll to the latest worker update every simulation step, ingest only non-null command frames, copy display diagnostics into `RuntimeSnapshot`, and send `DISARM` on a fatal worker update or dead worker.

- [ ] **Step 4: Add bounded shutdown and result fields**

```python
def _shutdown_camera(self) -> tuple[int | None, bool]:
    if self.camera_process is None:
        return None, False
    self.camera_stop.set()
    self.camera_process.join(timeout=3.0)
    if self.camera_process.is_alive():
        self.camera_process.terminate()
        self.camera_process.join(timeout=1.0)
    return self.camera_process.exitcode, self.camera_process.is_alive()
```

Call it before dashboard/backend queue closure, expose `camera_exitcode`, `camera_alive`, and final `armed` in `RuntimeResult`, and close the camera queue without blocking interpreter exit.

- [ ] **Step 5: Run runtime/regression tests and commit**

Run: `./.venv/Scripts/python.exe -m pytest tests/official/test_runtime.py tests/official/test_glove.py tests/official/test_arbitration.py -v`

Expected: all tests pass, including unchanged replay and glove cases.

```powershell
git add src/l20_official/runtime.py tests/official/test_runtime.py
git commit -m "feat: integrate camera worker with L20 runtime safety"
```

### Task 8: Fifth Qt camera tab

**Files:**
- Modify: `src/l20_official/dashboard.py`
- Modify: `tests/official/test_dashboard_qt.py`

**Interfaces:**
- Consumes: `RuntimeSnapshot.camera: CameraDisplayFrame | None`.
- Produces: aspect-preserving RGB `QLabel`, 21-point overlay visibility, and status labels for handedness/confidence/FPS/latency/service/safety.

- [ ] **Step 1: Write failing offscreen camera-tab tests**

```python
def test_dashboard_has_fifth_camera_tab_and_renders_snapshot() -> None:
    application = app()
    channel = queues()
    window = ControlStationWindow(channel, DashboardState.initial("right"))
    assert window.tabs.count() == 5
    assert window.tabs.tabText(4) == "摄像头遥操"
    channel.snapshots.put(RuntimeSnapshot(0.25, command(), None, camera_display()))
    window._consume_snapshots()
    assert window.camera_image.pixmap() is not None
    assert "21/21" in window.camera_status.text()
    assert "WSL READY" in window.camera_status.text()
    window.close()
    application.processEvents()
```

- [ ] **Step 2: Run the Qt test and confirm four-tab failure**

Run: `$env:QT_QPA_PLATFORM='offscreen'; ./.venv/Scripts/python.exe -m pytest tests/official/test_dashboard_qt.py -v`

Expected: the new test fails with `assert 4 == 5`.

- [ ] **Step 3: Build and update the camera tab**

```python
def _build_camera_tab(self) -> None:
    page = QtWidgets.QWidget()
    layout = QtWidgets.QVBoxLayout(page)
    self.camera_image = QtWidgets.QLabel("等待摄像头数据")
    self.camera_image.setAlignment(QtCore.Qt.AlignCenter)
    self.camera_image.setMinimumSize(640, 360)
    self.camera_status = QtWidgets.QLabel("CAMERA IDLE / WSL NOT READY / DISARMED")
    layout.addWidget(self.camera_image, 1)
    layout.addWidget(self.camera_status)
    self.tabs.addTab(page, "摄像头遥操")
```

Convert contiguous RGB bytes to a copied `QImage.Format_RGB888`, then a `QPixmap` scaled with `Qt.KeepAspectRatio | Qt.SmoothTransformation`. Display all diagnostics from the immutable camera record and update only on snapshot consumption.

- [ ] **Step 4: Run Qt and dashboard-model tests and commit**

Run: `$env:QT_QPA_PLATFORM='offscreen'; ./.venv/Scripts/python.exe -m pytest tests/official/test_dashboard_qt.py tests/official/test_dashboard_model.py -v`

Expected: all tests pass and the legacy four labels remain in their original order before the new fifth tab.

```powershell
git add src/l20_official/dashboard.py tests/official/test_dashboard_qt.py
git commit -m "feat: display camera skeleton in fifth dashboard tab"
```

### Task 9: CLI, optional dependencies and repeatable WSL setup

**Files:**
- Modify: `src/l20_official/cli.py`
- Modify: `pyproject.toml`
- Create: `scripts/setup_camera_wsl.ps1`
- Create: `tests/official/test_camera_cli.py`
- Modify: `tests/official/test_cli_official.py`

**Interfaces:**
- Consumes: runtime camera fields, config/model validators and WSL service `--validate`.
- Produces: `gui --input camera --camera`; `camera-validate --hand`; `camera-smoke --video --frames`; `.[camera]`; repeatable setup script.

- [ ] **Step 1: Write failing CLI parse/dispatch tests**

```python
def test_gui_accepts_camera_source_without_changing_defaults() -> None:
    args = parser().parse_args(["gui", "--input", "camera", "--camera", "0", "--frames", "2", "--no-viewer", "--no-dashboard", "--no-real-time"])
    assert args.input == "camera" and args.camera == "0"
    assert parser().parse_args(["gui"]).input == "manual"


def test_camera_validate_reports_missing_optional_dependency(monkeypatch, capsys) -> None:
    monkeypatch.setattr(camera_cli, "validate_native_camera", lambda: (_ for _ in ()).throw(RuntimeError("install .[camera]")))
    assert main(["camera-validate", "--hand", "right"]) == 1
    assert "install .[camera]" in capsys.readouterr().err
```

- [ ] **Step 2: Run CLI tests and confirm parser rejection**

Run: `./.venv/Scripts/python.exe -m pytest tests/official/test_camera_cli.py tests/official/test_cli_official.py -v`

Expected: camera commands/options fail to parse.

- [ ] **Step 3: Add optional dependencies and packaged data**

```toml
[project.optional-dependencies]
dev = ["pytest==8.4.1"]
camera = [
  "mediapipe==0.10.35",
  "opencv-contrib-python==4.13.0.92",
]

[tool.setuptools.data-files]
"share/l20_sim_platform/config" = ["config/*.json", "config/*.yaml"]
```

Keep default dependencies unchanged and retain every existing data-file entry.

- [ ] **Step 4: Add CLI commands with finite smoke behavior**

```python
camera_validate = commands.add_parser("camera-validate")
camera_validate.add_argument("--hand", choices=("left", "right", "both"), default="both")

camera_smoke = commands.add_parser("camera-smoke")
camera_smoke.add_argument("--hand", choices=("left", "right"), default="right")
camera_smoke.add_argument("--video", type=Path, required=True)
camera_smoke.add_argument("--frames", type=_positive, default=300)
```

For GUI add `camera` to input choices plus `--camera`, `--camera-model`, `--camera-width`, and `--camera-height`. Convert numeric camera strings to integers inside `CameraWorkerConfig`, keep file paths as paths, and have `camera-smoke` run dashboard/viewer disabled unless explicitly requested. Print `hardware_output=false` on every success path.

- [ ] **Step 5: Add a fail-fast PowerShell setup script**

```powershell
$ErrorActionPreference = 'Stop'
$Distro = 'Ubuntu-22.04'
wsl.exe -d $Distro -- bash -lc 'python3 -m venv .wsl-camera && .wsl-camera/bin/python -m pip install --upgrade pip && .wsl-camera/bin/pip install dex_retargeting==0.5.0 torch==2.13.0 pin==4.1.0 nlopt==2.10.0'
& $PSScriptRoot\..\.venv\Scripts\python.exe -m pip install -e "$PSScriptRoot\..[camera]"
& $PSScriptRoot\..\.venv\Scripts\python.exe -m l20_official camera-model-install
& $PSScriptRoot\..\.venv\Scripts\python.exe -m l20_official camera-validate --hand both
```

Resolve the project root before invoking WSL, install the Linux project editable without camera extras, download the model only when absent, verify byte count/digest before atomic rename, and exit nonzero on any native import, WSL, URDF, link, joint or optimizer failure.

- [ ] **Step 6: Run CLI tests and commit**

Run: `./.venv/Scripts/python.exe -m pytest tests/official/test_camera_cli.py tests/official/test_cli_official.py -v`

Expected: all new and existing CLI tests pass without requiring a physical camera.

```powershell
git add pyproject.toml src/l20_official/cli.py scripts/setup_camera_wsl.ps1 tests/official/test_camera_cli.py tests/official/test_cli_official.py
git commit -m "feat: add camera setup validation and smoke CLI"
```

### Task 10: Install dependencies and run real WSL contract checks

**Files:**
- Modify: `tests/official/test_wsl_retarget_service.py`
- Modify: `config/camera_assets.json` only if the downloaded official artifact contradicts the approved digest/size; stop and document evidence rather than silently accepting another artifact.

**Interfaces:**
- Consumes: setup script, both YAML configs, deterministic landmark JSONL.
- Produces: verified native imports and real named-q16 dex-retargeting output for both official L20 hands.

- [ ] **Step 1: Install the pinned native and WSL environments**

Run: `powershell -ExecutionPolicy Bypass -File scripts/setup_camera_wsl.ps1`

Expected: the script prints successful native imports, exact model digest, left/right URDF/config validation and exits 0.

- [ ] **Step 2: Add the opt-in real integration test**

```python
@pytest.mark.wsl_camera
@pytest.mark.parametrize("hand", ["left", "right"])
def test_real_wsl_service_returns_finite_named_q16(hand: str) -> None:
    client = DexRetargetClient(hand, project_root=PROJECT_ROOT)
    with client:
        client.request(recorded_frame(hand))
        result = wait_for_result(client, timeout=10.0)
    assert set(result.q16) == set(SDK_URDF_JOINT_TO_SLOT)
    assert np.isfinite(tuple(result.q16.values())).all()
    command = OfficialL20Mapper.for_hand(hand).to_command20(result.q16)
    assert len(command.values) == 20
```

- [ ] **Step 3: Run validation and both real integration cases**

Run: `./.venv/Scripts/python.exe -m l20_official camera-validate --hand both`

Expected: native camera/model plus both WSL optimizers report ready and `hardware_output=false`.

Run: `./.venv/Scripts/python.exe -m pytest tests/official/test_wsl_retarget_service.py -m wsl_camera -v`

Expected: two tests pass, one for each official L20 hand.

- [ ] **Step 4: Commit the integration gate**

```powershell
git add tests/official/test_wsl_retarget_service.py
git commit -m "test: verify real L20 WSL retargeting contract"
```

### Task 11: Usage documentation and deterministic end-to-end regression

**Files:**
- Create: `docs/camera-dex-retargeting-usage.md`
- Modify: `README.md`
- Modify: `tests/official/test_camera_cli.py`

**Interfaces:**
- Consumes: final CLI and setup behavior.
- Produces: copy-paste Windows instructions and a finite no-camera video test that verifies URDF motion and child cleanup.

- [ ] **Step 1: Add a synthetic-video CLI acceptance test**

```python
def test_camera_smoke_is_finite_moves_model_and_reaps_children(tmp_path: Path, monkeypatch) -> None:
    video = write_synthetic_hand_video(tmp_path / "hand.avi", frames=12)
    result = run_cli(["camera-smoke", "--hand", "right", "--video", str(video), "--frames", "12"])
    assert result.returncode == 0
    assert "frames=12" in result.stdout
    assert "moved=true" in result.stdout
    assert "camera_alive=false" in result.stdout
    assert "hardware_output=false" in result.stdout
```

The test monkeypatches landmark detection to replay `data/camera_landmarks_sample.jsonl`, but uses the real MuJoCo backend, mapper, arbitration and child shutdown path. This keeps the test deterministic while still exercising the video source.

- [ ] **Step 2: Run the acceptance test before documentation**

Run: `./.venv/Scripts/python.exe -m pytest tests/official/test_camera_cli.py::test_camera_smoke_is_finite_moves_model_and_reaps_children -v`

Expected: pass with no process named `l20-camera-teleop` left alive.

- [ ] **Step 3: Write concise operator documentation**

```markdown
# L20 摄像头遥操使用说明

1. 运行 `powershell -ExecutionPolicy Bypass -File scripts\setup_camera_wsl.ps1`。
2. 运行 `.\.venv\Scripts\python.exe -m l20_official camera-validate --hand both`。
3. 运行 `.\.venv\Scripts\python.exe -m l20_official gui --hand right --input camera --camera 0`。
4. 在控制站确认画面、21 个关节点和 `WSL READY` 后点击“武装遥操”；跟踪丢失会在 150 ms 内保持并解除武装。

摄像头仅控制手指，不移动手腕或掌根。本分支始终显示 `HARDWARE OUTPUT DISABLED`，不会向真机发命令。
```

Expand this with left/right handedness rules, camera index/video examples, five-tab descriptions, the q16 JSON glove/camera boundary, WSL restart diagnostics, model digest failure instructions, finite smoke command, and clean exit keys. Link it from README without changing earlier sample/glove commands.

- [ ] **Step 4: Run the complete regression suite**

Run: `$env:QT_QPA_PLATFORM='offscreen'; ./.venv/Scripts/python.exe -m pytest -v`

Expected: the original 154 tests plus all new tests pass; only explicitly unavailable hardware-camera cases may skip with a precise reason.

- [ ] **Step 5: Commit documentation and acceptance test**

```powershell
git add README.md docs/camera-dex-retargeting-usage.md tests/official/test_camera_cli.py
git commit -m "docs: add L20 camera teleoperation guide"
```

### Task 12: Final physical probe, verification and branch review

**Files:**
- Modify only files implicated by failures found in this task, always beginning with a reproducing test.

**Interfaces:**
- Consumes: complete branch and an available Windows camera if present.
- Produces: final verification evidence, clean working tree, no live child processes and a reviewed feature branch.

- [ ] **Step 1: Run static integrity checks**

Run: `git diff --check codex/official-l20-teleop-sensors...HEAD`

Expected: no whitespace errors.

Run: `./.venv/Scripts/python.exe -m compileall -q src`

Expected: exit 0 with no output.

- [ ] **Step 2: Re-run official model and camera validation**

Run: `./.venv/Scripts/python.exe -m l20_official validate --hand both`

Expected: both hands report `ok=true`, 21 revolute joints, 5 mimics, official mapping and `hardware_output=false`.

Run: `./.venv/Scripts/python.exe -m l20_official camera-validate --hand both`

Expected: MediaPipe/model and both real WSL retarget services report valid.

- [ ] **Step 3: Run the full suite again from a clean process**

Run: `$env:QT_QPA_PLATFORM='offscreen'; ./.venv/Scripts/python.exe -m pytest -q`

Expected: zero failures and the test count is at least 154.

- [ ] **Step 4: Probe a physical camera without assuming availability**

Run: `./.venv/Scripts/python.exe -m l20_official camera-probe --camera 0 --frames 30`

Expected when a camera is available: 30 frames, at least one 21-landmark observation, annotated-frame dimensions, and clean exit 0. If Windows reports no camera, record `physical camera unavailable` as the only manual acceptance item not executed; do not weaken automated coverage or claim a live-camera pass.

- [ ] **Step 5: Manually inspect interactive correspondence when a camera is available**

Run: `./.venv/Scripts/python.exe -m l20_official gui --hand right --input camera --camera 0`

Expected: MuJoCo and the five-tab station open; the camera tab shows the live 21-point skeleton; arming lets finger flexion move the official right L20 URDF smoothly; wrist motion does not move `base_link`; hiding the hand holds/disarms within 150 ms; closing Qt leaves no WSL or camera worker.

- [ ] **Step 6: Review the branch diff against every approved boundary**

Run: `git diff --stat codex/official-l20-teleop-sensors...HEAD; git status --short --branch`

Expected: only camera integration, tests and documentation are added; the branch is `codex/l20-camera-dex-retargeting`; the working tree is clean.

- [ ] **Step 7: Record any verification-only corrections in one final commit**

```powershell
git add src tests config data scripts docs README.md pyproject.toml
git commit -m "fix: harden L20 camera teleoperation verification"
```

If verification required no corrections, do not create an empty commit.
