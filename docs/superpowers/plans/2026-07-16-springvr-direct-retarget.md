# SpringVR SDK Direct Retarget Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Add a default SpringVR direct-retarget mode that drives the L20 simulation from Miiglove SDK local quaternions without mandatory calibration, with optional one-action open-zero and a compact, explicit visualization.

**Architecture:** Keep Miiglove and the existing UDP receiver/health monitor as the device boundary. Put quaternion-to-L20 conversion in a new pure `SpringVrDirectRetargeter`, let `OfficialRuntime` select direct or legacy calibrated behavior, and publish immutable per-joint metrics for Qt to render without recomputing mapping logic.

**Tech Stack:** Python 3.11, NumPy-free quaternion helpers already used by `l20_official`, PySide6/pyqtgraph dashboard, pytest, MuJoCo simulation.

## Global Constraints

- Preserve `codex/springvr-glove-teleop` unchanged; implement on `codex/springvr-direct-retarget`.
- Miiglove remains the supported USB/SDK bridge; do not load `SpringVR_Comm.dll`.
- `direct` is the new default; `calibrated` remains available for backward compatibility.
- Direct mode must not require an initialization gesture before mapping becomes ready.
- Optional open-zero is session-only, samples 30 stable frames at approximately 30 Hz, and never partially replaces a valid reference.
- Every action that changes receiver or zero state DISARMs first.
- Watchdog remains 150 ms; explicit ARM remains mandatory.
- Simulation only: every validation path must retain `hardware_output=false`.
- Write a failing test and observe the expected failure before each production behavior change.

---

### Task 1: Pure Direct-Retarget Model

**Files:**
- Create: `src/l20_official/springvr_direct_retargeting.py`
- Modify: `src/l20_official/springvr_frames.py`
- Create: `tests/official/test_springvr_direct_retargeting.py`

**Interfaces:**
- Produces: `SpringVrJointMetric(name, normalized, deadzone, saturated)` in `springvr_frames.py`.
- Produces: `SpringVrDirectResult(command, joints, finger_flexion, lateral)`.
- Produces: `SpringVrDirectRetargeter(hand, neutral_rotations=None)` with `map(frame)`, `apply_open_zero(frames)`, and `reset_sdk_default()`.
- Consumes: `SpringVrFrame`, `OfficialL20Mapper`, `relative_rotation_vector`, and selected-hand SDK bone indices.

- [ ] **Step 1: Write failing tests for immediate default mapping**

Add tests that construct identity SDK frames and axis-angle rotations for the selected hand. The wished-for API is:

```python
retargeter = SpringVrDirectRetargeter("left")
result = retargeter.map(_frame(rotations=rotations))
assert result.command.values[11:15] == (255.0,) * 4
assert tuple(item.name for item in result.joints) == tuple(SDK_URDF_JOINT_TO_SLOT)
assert all(0.0 <= item.normalized <= 1.0 for item in result.joints)
assert result.finger_flexion[1] > 0.5
```

Cover identity/open output, one-finger flexion, all five fingers, four-finger lateral motion, thumb opposition, left/right hand bone selection, clamp/saturation, and wrong rotation count.

- [ ] **Step 2: Run the new test file and verify RED**

Run:

```powershell
.\.venv\Scripts\python.exe -m pytest tests\official\test_springvr_direct_retargeting.py -q
```

Expected: collection fails because `l20_official.springvr_direct_retargeting` does not exist.

- [ ] **Step 3: Add immutable metric/result types**

Add to `springvr_frames.py`:

```python
@dataclass(frozen=True, slots=True)
class SpringVrJointMetric:
    name: str
    normalized: float
    deadzone: bool
    saturated: bool
```

In the new module define:

```python
@dataclass(frozen=True, slots=True)
class SpringVrDirectResult:
    command: OfficialCommand20
    joints: tuple[SpringVrJointMetric, ...]
    finger_flexion: tuple[float, float, float, float, float]
    lateral: tuple[float, float, float, float, float]
```

- [ ] **Step 4: Implement minimal direct quaternion mapping**

Define explicit hand bone groups `(33..47)` and `(18..32)`, identity SDK neutral quaternions, fixed deadzones, and fixed channel ranges. For each bone use:

```python
relative = relative_rotation_vector(reference, current)
flexion = max(0.0, math.sqrt(sum(component * component for component in relative)) - FLEX_DEADZONE)
```

Use the proximal signed secondary component for lateral movement, mirror it by hand, and form the 16 `q16` names required by `SDK_URDF_JOINT_TO_SLOT`. Convert through `OfficialL20Mapper.for_hand(hand).to_command20(q16)` so official joint limits and reserved slots remain authoritative. Set `deadzone` from the pre-clamp magnitude and `saturated` when the requested q16 value reaches a joint limit.

- [ ] **Step 5: Verify direct mapping GREEN**

Run the new test file. Expected: all tests pass.

- [ ] **Step 6: Write failing tests for optional open-zero atomicity**

Add tests proving:

```python
old_reference = retargeter.neutral_rotations
retargeter.apply_open_zero(stable_frames)
assert retargeter.neutral_source == "session_open_zero"
assert retargeter.map(stable_frames[-1]).finger_flexion[1] < 0.05

with pytest.raises(ValueError, match="stable"):
    retargeter.apply_open_zero(jittering_frames)
assert retargeter.neutral_rotations == old_reference
```

Also cover fewer than 30 frames, mixed device IDs, mixed coordinate spaces, non-increasing timestamps, gaps at/above 150 ms, and `reset_sdk_default()`.

- [ ] **Step 7: Run zero tests and verify RED**

Expected failure: missing `apply_open_zero`, `neutral_source`, or required validation.

- [ ] **Step 8: Implement atomic open-zero and reset**

Validate the entire tuple first, compute median canonical quaternions into a local variable, then assign `self._neutral_rotations` once. Reuse the timing/stability limits from `springvr_calibration.py`; never mutate the reference before validation completes.

- [ ] **Step 9: Run Task 1 tests and commit**

```powershell
.\.venv\Scripts\python.exe -m pytest tests\official\test_springvr_direct_retargeting.py -q
git add src/l20_official/springvr_direct_retargeting.py src/l20_official/springvr_frames.py tests/official/test_springvr_direct_retargeting.py
git commit -m "feat: add direct SpringVR retargeter"
```

---

### Task 2: CLI and Runtime Mode Selection

**Files:**
- Modify: `src/l20_official/cli.py`
- Modify: `src/l20_official/runtime.py`
- Modify: `src/l20_official/springvr_frames.py`
- Modify: `tests/official/test_cli_official.py`
- Modify: `tests/official/test_springvr_runtime.py`

**Interfaces:**
- Produces: `RuntimeConfig.springvr_retarget: str = "direct"`.
- Produces: CLI `--springvr-retarget {direct,calibrated}`.
- Produces: actions `CAPTURE_OPEN_ZERO` and `RESET_DIRECT_ZERO` while retaining legacy calibration actions.
- Consumes: `SpringVrDirectRetargeter` and `SpringVrDirectResult` from Task 1.

- [ ] **Step 1: Write failing config and CLI tests**

Assert the GUI parser defaults to `direct`, explicit `calibrated` reaches `RuntimeConfig`, and invalid values are rejected. Add `RuntimeConfig(springvr_retarget="invalid")` validation.

- [ ] **Step 2: Run focused CLI tests and verify RED**

```powershell
.\.venv\Scripts\python.exe -m pytest tests\official\test_cli_official.py -q
```

Expected: `RuntimeConfig` or parser lacks `springvr_retarget`.

- [ ] **Step 3: Implement mode argument and validation**

Add:

```python
springvr_retarget: str = "direct"
```

Validate membership in `{"direct", "calibrated"}` and add:

```python
gui.add_argument(
    "--springvr-retarget",
    choices=("direct", "calibrated"),
    default="direct",
)
```

Pass the parsed value into `RuntimeConfig`.

- [ ] **Step 4: Verify CLI GREEN**

Run focused CLI tests and confirm pass.

- [ ] **Step 5: Write failing runtime tests for direct readiness**

Add tests showing that three valid auto-device frames create a direct retargeter, direct mode does not load a calibration file, an accepted pose produces a non-safe command, and calibrated mode retains the old file/three-stage behavior.

Assert direct integrity names exactly equal:

```python
(
    "sdk", "usb", "miiglove", "udp", "protocol", "mapping", "joint_data"
)
```

and direct mode can arm only when these seven checks pass and the stream is fresh.

- [ ] **Step 6: Run focused runtime tests and verify RED**

```powershell
.\.venv\Scripts\python.exe -m pytest tests\official\test_springvr_runtime.py -q
```

Expected: direct mode still requires `springvr_calibration`.

- [ ] **Step 7: Integrate direct retargeter without changing calibrated path**

Maintain separate attributes:

```python
self.springvr_direct_retargeter: SpringVrDirectRetargeter | None = None
self._springvr_direct_result: SpringVrDirectResult | None = None
```

After device/coordinate confirmation, instantiate direct mode for the configured hand. In `_poll_springvr`, call the selected retargeter, store the immutable result, and ingest its command through the existing arbiter. Update `_springvr_can_arm()` and `_springvr_feedback()` to branch explicitly on mode; never silently fall back between modes.

- [ ] **Step 8: Verify runtime GREEN and calibrated regression**

Run the entire `test_springvr_runtime.py`; expected all old and new tests pass.

- [ ] **Step 9: Commit mode selection**

```powershell
git add src/l20_official/cli.py src/l20_official/runtime.py src/l20_official/springvr_frames.py tests/official/test_cli_official.py tests/official/test_springvr_runtime.py
git commit -m "feat: make direct SpringVR mapping the default"
```

---

### Task 3: Optional Open-Zero Runtime Workflow

**Files:**
- Modify: `src/l20_official/runtime.py`
- Modify: `src/l20_official/springvr_frames.py`
- Modify: `tests/official/test_springvr_runtime.py`

**Interfaces:**
- Produces: `SpringVrAction.CAPTURE_OPEN_ZERO` and `RESET_DIRECT_ZERO`.
- Produces: feedback fields `zero_status` and `zero_message`.
- Consumes: Task 1 `apply_open_zero()` and `reset_sdk_default()`.

- [ ] **Step 1: Write failing action-order and safety tests**

Test that `CAPTURE_OPEN_ZERO` in direct mode immediately DISARMs, samples at the existing approximately 30 Hz calibration pace, applies after 30 frames, and reports `session_open_zero`. Test that `RESET_DIRECT_ZERO` DISARMs and restores `sdk_default`. Both actions in calibrated mode must return an explicit “direct mode only” message without mutating calibration state.

- [ ] **Step 2: Run focused tests and verify RED**

Expected: new action enum members and zero feedback do not exist.

- [ ] **Step 3: Implement zero capture state**

Reuse `_springvr_calibration_samples` pacing only after renaming it to mode-neutral zero/capture state or adding a dedicated `_springvr_zero_samples`. On stale transition clear partial samples and keep the previous direct neutral. On success clear the stage and publish `张开归零已应用（本次会话）`; on failure publish the exception and preserve the prior reference.

- [ ] **Step 4: Add failure-path tests**

Cover stale during capture, identity change, jitter rejection, receiver recheck, and launch recheck. Each must leave the runtime DISARMED and never apply a partial zero.

- [ ] **Step 5: Run runtime suite and commit**

```powershell
.\.venv\Scripts\python.exe -m pytest tests\official\test_springvr_runtime.py -q
git add src/l20_official/runtime.py src/l20_official/springvr_frames.py tests/official/test_springvr_runtime.py
git commit -m "feat: add optional SpringVR open zero"
```

---

### Task 4: Compact Direct-Mapping Visualization

**Files:**
- Modify: `src/l20_official/dashboard.py`
- Modify: `tests/official/test_dashboard_qt.py`

**Interfaces:**
- Consumes: `SpringVrFeedback.mapping_mode`, `mapping_ready`, `mapping_message`, `zero_status`, `zero_message`, and 16 `SpringVrJointMetric` entries.
- Produces: five finger rows with proximal/intermediate/distal progress bars and lateral/opposition labels.
- Produces: optional zero/reset buttons and an advanced raw-data section collapsed by default.

- [ ] **Step 1: Write failing widget construction tests**

Assert direct mode creates exactly five named finger rows, 16 mapping progress widgets, buttons labelled `张开归零（可选）` and `恢复 SDK 默认`, and a checkable advanced group whose content starts hidden.

- [ ] **Step 2: Run Qt tests and verify RED**

```powershell
$env:QT_QPA_PLATFORM='offscreen'
.\.venv\Scripts\python.exe -m pytest tests\official\test_dashboard_qt.py -q
```

Expected: the new widgets/attributes do not exist.

- [ ] **Step 3: Build the compact mapping panel**

Use a `QGridLayout` with rows `拇指/食指/中指/无名指/小指` and columns `侧摆/对掌`, `近节`, `中节`, `远节`. Use `QProgressBar(0, 100)` for normalized values and style properties `state=normal|deadzone|saturated`. Connect the two buttons to the new action enum values.

Wrap the existing 48-row quaternion table and raw20/q16 diagnostic labels in a checkable `QGroupBox("高级诊断：48 骨骼与原始命令")`, start it unchecked, and toggle the content widget visibility.

- [ ] **Step 4: Write failing update/wording tests**

Feed ready direct feedback and assert:

```python
assert "直接映射就绪" in window.springvr_mapping_status.text()
assert window.springvr_joint_bars["index_joint1"].value() == 72
assert "SDK 默认" in window.springvr_zero_status.text()
assert window.arm_button.isEnabled()
```

Feed stale, invalid-joint, zero-capturing, and saturated feedback; assert explicit Chinese next-step text, disabled ARM, and correct style properties.

- [ ] **Step 5: Implement feedback rendering and ARM gate**

Qt must only render published metrics. It must not import quaternion math or recreate the mapper. Direct mode uses `mapping` and `joint_data` checks; calibrated mode continues rendering its three calibration buttons/status when explicitly selected.

- [ ] **Step 6: Run Qt suite and commit**

```powershell
$env:QT_QPA_PLATFORM='offscreen'
.\.venv\Scripts\python.exe -m pytest tests\official\test_dashboard_qt.py -q
git add src/l20_official/dashboard.py tests/official/test_dashboard_qt.py
git commit -m "feat: visualize direct glove retargeting"
```

---

### Task 5: Documentation, Regression, and Live Glove Verification

**Files:**
- Create: `docs/springvr-direct-retarget-usage.md`
- Modify: `docs/verification.md`

**Interfaces:**
- Documents the default direct workflow, optional open-zero, calibrated fallback, seven integrity checks, ARM, and troubleshooting.

- [ ] **Step 1: Write the direct-mode operating manual**

Include the exact launch command:

```powershell
.\.venv\Scripts\python.exe -m l20_official gui --hand left --input springvr `
  --springvr-retarget direct --springvr-sdk-root 'D:\yezq\Spring_SDK' --frames 0
```

State that no initialization is required, open-zero is optional/session-only, ARM is explicit, and hardware output is disabled. Include a concise visual legend and calibrated fallback command.

- [ ] **Step 2: Run static and focused verification**

```powershell
git diff --check
$env:QT_QPA_PLATFORM='offscreen'
.\.venv\Scripts\python.exe -m pytest tests\official\test_springvr_protocol.py tests\official\test_springvr_health.py tests\official\test_springvr_calibration.py tests\official\test_springvr_direct_retargeting.py tests\official\test_springvr_launcher.py tests\official\test_springvr_runtime.py tests\official\test_dashboard_qt.py tests\official\test_cli_official.py -q
```

Expected: zero failures and no diff whitespace errors.

- [ ] **Step 3: Run full regression and mapping validation**

```powershell
.\.venv\Scripts\python.exe -m pytest -q
.\.venv\Scripts\python.exe -m l20_official validate --hand both
```

Expected: all tests pass; both hands report `ok=true` and `hardware_output=false`.

- [ ] **Step 4: Verify the real SDK stream without GUI port contention**

Close only the L20 GUI process, keep Miiglove running, then run:

```powershell
.\.venv\Scripts\python.exe -m l20_official springvr-listen `
  --host 0.0.0.0 --port 7652 --count 100 --timeout 1.0
```

Expected: device 1/local pose counters strictly increase and exit code is 0.

- [ ] **Step 5: Launch and inspect the live direct UI**

Start the exact direct command from Step 1. Without clicking any zero button, verify nonzero FPS, positive frame age, 48 valid quaternions, `直接映射就绪`, five finger rows, seven passing checks after valid joint data, and HOLD/unarmed. Exercise optional open-zero only while the wearer holds a naturally open hand; verify approximately one-second capture and no automatic ARM.

- [ ] **Step 6: Record evidence and commit docs/final fixes**

Update `docs/verification.md` with test counts, real counter range, FPS/age, device/coordinate, direct readiness, zero behavior, and any physical validation that was actually performed. Do not claim finger-direction acceptance without observed wearer motion.

```powershell
git add docs/springvr-direct-retarget-usage.md docs/verification.md
git commit -m "docs: add direct glove operating guide"
git status --short --branch
```

Expected: clean worktree on `codex/springvr-direct-retarget`.
