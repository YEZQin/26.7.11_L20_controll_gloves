# L20 Immediate URDF-Aligned Retargeting Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Restore first-valid-frame L20 camera control from `e587350` while aligning every human target vector to the official L20 URDF palm frame and link lengths, and provide an explicitly visible sample-video command.

**Architecture:** Keep the previous full-16-joint dex-retargeting service and Windows/Qt camera lifecycle. Convert official MANO landmarks into palm-local vectors, align the pinned official-video open directions to the corresponding official URDF reachable-neutral vectors, and rotate them into the robot base before optimization. Start dex-retargeting from that same zero-nearest reachable pose so its under-constrained vector objective cannot select a curled midpoint solution. A 15-degree neutral angular deadband suppresses open-hand camera/anatomical noise without gating startup. `camera-smoke` stays headless by default and gains `--show` for the MuJoCo and camera windows.

**Tech Stack:** Python 3.11 on Windows, Python 3.10/Pinocchio/dex-retargeting in WSL Ubuntu 22.04, MediaPipe Tasks, MuJoCo, PySide6, pytest.

## Global Constraints

- Branch base is `e587350`; preserve `codex/l20-camera-dex-retargeting` unchanged.
- Do not require open-hand calibration; the first valid optimizer result must be publishable.
- Do not modify official URDF, mesh, MJCF, SDK 20-slot definitions, CAN, ROS2, or hardware output.
- Use exact official joint names for every reorder; never rely on parser joint index order.
- Invalid geometry, wrong hand, stale output, and optimizer failure must retain the existing HOLD/DISARM behavior.
- `camera-smoke` remains headless unless `--show` is explicit.

---

### Task 1: Human-to-URDF Reference Geometry

**Files:**
- Create: `src/l20_official/retarget_geometry.py`
- Create: `tests/official/test_retarget_geometry.py`

**Interfaces:**
- Consumes: MANO `landmarks: object`, config `human_indices: object`, Pinocchio-compatible retargeting engine, ten origin/task link names, and `hand: Literal["left", "right"]`.
- Produces: `RobotVectorGeometry(palm_basis, vector_lengths, neutral_directions)`, pinned/provenanced human neutral directions, `measure_robot_geometry(...)`, and `aligned_vector_reference(...) -> np.ndarray` with exact shape `(10, 3)` and dtype `float32`.

- [ ] **Step 1: Write failing invariance, mirroring and invalid-input tests**

Create tests that construct a non-degenerate 21-point hand, apply arbitrary translation, a proper 3D rotation and uniform scale, then assert `aligned_vector_reference` is unchanged within `1e-5`. Mirror the hand and use the opposite hand label, asserting the same reference. Assert zero palm length, a zero configured vector, non-finite points, wrong index shape, non-orthogonal robot basis, and non-positive robot length raise `ValueError`.

- [ ] **Step 2: Run RED tests**

```powershell
.\.venv\Scripts\python.exe -m pytest tests\official\test_retarget_geometry.py -q
```

Expected: collection fails because `l20_official.retarget_geometry` does not exist.

- [ ] **Step 3: Implement palm-local and robot geometry conversion**

Implement these exact public signatures:

```python
Hand = Literal["left", "right"]

@dataclass(frozen=True, slots=True)
class RobotVectorGeometry:
    palm_basis: np.ndarray      # rows: lateral, normal, forward in robot base
    vector_lengths: np.ndarray  # shape (10,)

def measure_robot_geometry(
    retargeting: Any,
    origin_names: Sequence[str],
    task_names: Sequence[str],
    hand: Hand,
) -> RobotVectorGeometry: ...

def aligned_vector_reference(
    landmarks: object,
    human_indices: object,
    geometry: RobotVectorGeometry,
    hand: Hand,
) -> np.ndarray: ...
```

Use `forward = unit(point[9] - point[0])`, `lateral = unit(reject(point[5] - point[17], forward))`, and `normal = unit(cross(lateral, forward)) * {"right": 1, "left": -1}[hand]`. Express configured human vectors in this basis, divide each row by its own length, apply the pinned neutral-direction alignment and angular deadband, multiply by the corresponding robot reachable-neutral length, then rotate through `geometry.palm_basis`. Freeze defensive float arrays and validate the basis is orthonormal with determinant magnitude one. The selected left/right normal convention intentionally allows the individual palm basis to be a reflection; human and robot use the same convention, so their composed mapping remains orientation-consistent.

- [ ] **Step 4: Run GREEN tests**

```powershell
.\.venv\Scripts\python.exe -m pytest tests\official\test_retarget_geometry.py -q
```

Expected: all geometry tests pass.

- [ ] **Step 5: Commit**

```powershell
git add src/l20_official/retarget_geometry.py tests/official/test_retarget_geometry.py
git commit -m "feat: align hand vectors to L20 URDF geometry"
```

### Task 2: Immediate Full-16 WSL Retargeting

**Files:**
- Modify: `src/l20_official/wsl_retarget_service.py`
- Modify: `tests/official/test_wsl_retarget_service.py`
- Verify: `config/dex_l20_left.yaml`
- Verify: `config/dex_l20_right.yaml`

**Interfaces:**
- Consumes: Task 1 `measure_robot_geometry` and `aligned_vector_reference`.
- Produces: `RetargetingService(..., geometry)` whose first valid `retarget_once` request returns exact official q16 without calibration state.

- [ ] **Step 1: Write failing service tests**

Add tests that assert the config target list equals the 16 keys of `SDK_URDF_JOINT_TO_SLOT`, the first request calls the optimizer once with a `(10, 3)` aligned reference, translation/rotation/scale variants produce the same reference, optimizer qpos is reordered by name, and values outside official limits are exactly clamped. Assert malformed/degenerate landmarks produce a protocol error rather than a command.

- [ ] **Step 2: Run RED tests**

```powershell
.\.venv\Scripts\python.exe -m pytest tests\official\test_wsl_retarget_service.py -q
```

Expected: new alignment and geometry assertions fail against the direct-MANO implementation.

- [ ] **Step 3: Integrate geometry without a calibration gate**

Extend `RetargetingService` with `geometry: RobotVectorGeometry`. In `build_service`, set the optimizer's initial `last_qpos` to each official joint limit's zero-nearest value, measure geometry from that reachable pose and the configured origin/task link names, and reset the optimizer limits with `epsilon=0.0`. Replace the direct landmark subtraction in `retarget_once` with:

```python
reference = aligned_vector_reference(
    landmarks,
    service.retargeting.optimizer.target_link_human_indices,
    service.geometry,
    hand,
)
qpos = np.asarray(service.retargeting.retarget(reference), dtype=float)
```

Keep all 16 independent target joints. Reorder by `service.retargeting.joint_names`, reject missing/non-finite output, and clamp each named result with `SDK_L20_MINIMUMS/MAXIMUMS` through `SDK_URDF_JOINT_TO_SLOT`. Do not add calibration state or a fixed open pose.

- [ ] **Step 4: Run service and camera pipeline tests**

```powershell
.\.venv\Scripts\python.exe -m pytest tests\official\test_wsl_retarget_service.py tests\official\test_dex_service.py tests\official\test_camera_teleop.py tests\official\test_runtime.py -q
```

Expected: all pass and the first valid result creates a camera `SourceFrame`.

- [ ] **Step 5: Commit**

```powershell
git add src/l20_official/wsl_retarget_service.py tests/official/test_wsl_retarget_service.py
git commit -m "fix: restore immediate full-joint L20 retargeting"
```

### Task 3: Visible Sample Video and End-to-End Acceptance

**Files:**
- Modify: `src/l20_official/cli.py`
- Modify: `tests/official/test_camera_cli.py`
- Modify: `docs/camera-dex-retargeting-usage.md`
- Modify: `docs/verification.md`

**Interfaces:**
- Consumes: existing `camera-smoke` and `OfficialRuntime`.
- Produces: `camera-smoke --show` that sets both `viewer=True` and `gui=True`; default smoke stays headless.

- [ ] **Step 1: Write failing CLI tests**

Assert default `camera-smoke` creates `RuntimeConfig(viewer=False, gui=False)`, while `camera-smoke --show` creates `RuntimeConfig(viewer=True, gui=True)`. Assert the visible-video command retains `camera_auto_arm=True`, the selected hand and input video path.

- [ ] **Step 2: Run RED CLI tests**

```powershell
.\.venv\Scripts\python.exe -m pytest tests\official\test_camera_cli.py -q
```

Expected: parser rejects `--show`.

- [ ] **Step 3: Implement `--show` and update documentation**

Add `camera_smoke.add_argument("--show", action="store_true")` and pass `viewer=args.show, gui=args.show` into `RuntimeConfig`. Document these distinct commands:

```powershell
# finite, headless verification
.\.venv\Scripts\python.exe -m l20_official camera-smoke --hand left --video ".upstream\dex-retargeting\example\vector_retargeting\data\human_hand_video.mp4" --frames 120

# finite verification with MuJoCo and camera skeleton windows
.\.venv\Scripts\python.exe -m l20_official camera-smoke --hand left --video ".upstream\dex-retargeting\example\vector_retargeting\data\human_hand_video.mp4" --frames 600 --show

# physical camera
.\.venv\Scripts\python.exe -m l20_official gui --hand left --input camera --camera 0
```

Remove all instructions that tell the user to wait for open-hand calibration.

- [ ] **Step 4: Run complete automated verification**

```powershell
.\.venv\Scripts\python.exe -m pytest -q
.\.venv\Scripts\python.exe -m compileall -q src tests
git diff --check
.\.venv\Scripts\python.exe -m l20_official camera-validate --hand both
.\.venv\Scripts\python.exe -m l20_official camera-smoke --hand left --video ".upstream\dex-retargeting\example\vector_retargeting\data\human_hand_video.mp4" --frames 120
```

Expected: zero failures; both WSL hands report q16=16; the first 120 video frames report nonzero landmark and command frames, `moved=true`, `camera_alive=false`, and `hardware_output=false`.

- [ ] **Step 5: Commit**

```powershell
git add src/l20_official/cli.py tests/official/test_camera_cli.py docs/camera-dex-retargeting-usage.md docs/verification.md
git commit -m "feat: show the L20 sample video on demand"
```
