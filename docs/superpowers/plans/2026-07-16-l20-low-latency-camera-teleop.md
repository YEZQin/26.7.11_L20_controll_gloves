# L20 Low-Latency Camera Teleoperation Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Reduce camera-to-L20 software response delay by approximately 223 ms without changing the existing teleoperation architecture or non-camera behavior.

**Architecture:** Keep the full camera/MediaPipe/WSL/dex-retargeting/arbiter/MuJoCo chain. Raise only the existing dex-retargeting low-pass alpha and camera-only command-smoother rate, and validate those values at their owning boundaries so configuration drift fails closed.

**Tech Stack:** Python 3.12 on Windows, Python 3.10 with dex-retargeting/Pinocchio in WSL Ubuntu 22.04, MuJoCo 3.10, pytest.

## Global Constraints

- Branch from the current complete SpringVR-plus-camera version; preserve all previous branches.
- Camera low-pass alpha is exactly `0.35` for both official L20 hands.
- Camera command smoothing is exactly `3000 raw-unit/s`.
- Every non-camera input retains `600 raw-unit/s` smoothing.
- Do not change the 30 Hz arbiter, 150 ms watchdog, URDF/MJCF assets, joint mapping, actuator parameters, queue sizes, ARM/DISARM behavior, or hardware-disabled boundary.
- No new CLI option is added.

---

### Task 1: Enforce the Responsive dex-retargeting Filter

**Files:**
- Modify: `tests/official/test_wsl_retarget_service.py`
- Modify: `src/l20_official/wsl_retarget_service.py`
- Modify: `config/dex_l20_left.yaml`
- Modify: `config/dex_l20_right.yaml`

**Interfaces:**
- Consumes: `load_vector_config(hand: str, project_root: Path) -> dict[str, Any]`.
- Produces: `CAMERA_LOW_PASS_ALPHA = 0.35` and a configuration contract that rejects any other fixed alpha.

- [ ] **Step 1: Write the failing configuration and response tests**

Add tests that import `CAMERA_LOW_PASS_ALPHA`, assert it equals `0.35`, assert
both `load_vector_config` results contain the same value, and exercise the
upstream recurrence `y += alpha * (x - y)` for six unit-step updates:

```python
def test_camera_filter_reaches_ninety_percent_within_six_frames() -> None:
    value = 0.0
    samples = []
    for _ in range(6):
        value += CAMERA_LOW_PASS_ALPHA * (1.0 - value)
        samples.append(value)
    assert samples[-1] >= 0.90
    assert all(left <= right <= 1.0 for left, right in pairwise(samples))
```

Add a temporary-config test that loads the checked-in right-hand JSON, changes
`low_pass_alpha` to `0.2`, writes it under `tmp_path`, monkeypatches
`wsl_retarget_service._config_path` to return that file, and asserts
`load_vector_config("right", ROOT)` raises `ValueError` containing
`low_pass_alpha`.

- [ ] **Step 2: Run the tests and verify RED**

Run:

```powershell
.\.venv\Scripts\python.exe -m pytest tests\official\test_wsl_retarget_service.py -q
```

Expected: collection fails because `CAMERA_LOW_PASS_ALPHA` does not exist, or
the new value assertions fail against `0.2`.

- [ ] **Step 3: Implement the minimal filter configuration change**

In `wsl_retarget_service.py`, define:

```python
CAMERA_LOW_PASS_ALPHA = 0.35
```

In `load_vector_config`, require:

```python
if config.get("low_pass_alpha") != CAMERA_LOW_PASS_ALPHA:
    raise ValueError(
        f"retarget config low_pass_alpha must be {CAMERA_LOW_PASS_ALPHA}"
    )
```

Change the JSON-compatible YAML value in both hand configurations from `0.2`
to `0.35`.

- [ ] **Step 4: Run the focused tests and verify GREEN**

Run:

```powershell
.\.venv\Scripts\python.exe -m pytest tests\official\test_wsl_retarget_service.py tests\official\test_retarget_geometry.py -q
```

Expected: all tests pass.

- [ ] **Step 5: Commit Task 1**

```powershell
git add tests/official/test_wsl_retarget_service.py src/l20_official/wsl_retarget_service.py config/dex_l20_left.yaml config/dex_l20_right.yaml
git commit -m "perf: reduce L20 camera retarget filter delay"
```

### Task 2: Increase Only the Camera Command Bandwidth

**Files:**
- Modify: `tests/official/test_runtime.py`
- Modify: `src/l20_official/runtime.py`

**Interfaces:**
- Consumes: `OfficialRuntime(RuntimeConfig(...)).smoother`.
- Produces: `DEFAULT_COMMAND_SMOOTHING_RATE = 600.0` and `CAMERA_COMMAND_SMOOTHING_RATE = 3000.0`.

- [ ] **Step 1: Write failing camera and non-camera rate tests**

Replace the old `1800` assertion with `3000`, assert every non-camera mode uses
`600`, and assert a 255-unit camera step reaches the target within 43 calls at
`dt=0.002`:

```python
@pytest.mark.parametrize("mode", ["manual", "glove", "ros2", "springvr"])
def test_non_camera_live_modes_keep_the_stable_smoothing_rate(mode):
    runtime = OfficialRuntime(
        RuntimeConfig(hand="right", input=mode),
        camera_target=lambda *_args: None,
    )
    assert runtime.smoother.max_delta_per_second == 600.0

def test_replay_keeps_the_stable_smoothing_rate():
    path = Path(__file__).parents[2] / "data" / "glove_sample.jsonl"
    runtime = OfficialRuntime(
        RuntimeConfig(hand="right", input="replay", replay_path=path),
        camera_target=lambda *_args: None,
    )
    assert runtime.smoother.max_delta_per_second == 600.0

def test_camera_full_range_finishes_within_eighty_six_milliseconds():
    runtime = OfficialRuntime(
        RuntimeConfig(hand="right", input="camera"),
        camera_target=lambda *_args: None,
    )
    target = OfficialCommand20.from_values([0] * 20)
    response = None
    for _ in range(43):
        response = runtime.smoother.apply(target, dt=0.002)
    assert response == target
```

- [ ] **Step 2: Run the tests and verify RED**

Run:

```powershell
.\.venv\Scripts\python.exe -m pytest tests\official\test_runtime.py -q
```

Expected: camera rate remains `1800` and the 43-step completion assertion fails.

- [ ] **Step 3: Implement the minimal camera-only rate change**

In `runtime.py`, define and use:

```python
DEFAULT_COMMAND_SMOOTHING_RATE = 600.0
CAMERA_COMMAND_SMOOTHING_RATE = 3000.0

smoothing_rate = (
    CAMERA_COMMAND_SMOOTHING_RATE
    if config.input == "camera"
    else DEFAULT_COMMAND_SMOOTHING_RATE
)
```

Do not modify `CommandSmoother`, `ControlArbiter`, or the MuJoCo backend.

- [ ] **Step 4: Run focused safety and runtime tests and verify GREEN**

Run:

```powershell
.\.venv\Scripts\python.exe -m pytest tests\official\test_runtime.py tests\official\test_arbitration.py tests\test_mujoco_backend.py -q
```

Expected: all tests pass, including the unchanged 30 Hz and watchdog tests.

- [ ] **Step 5: Commit Task 2**

```powershell
git add tests/official/test_runtime.py src/l20_official/runtime.py
git commit -m "perf: increase L20 camera command bandwidth"
```

### Task 3: Documentation and End-to-End Acceptance

**Files:**
- Modify: `docs/camera-dex-retargeting-usage.md`
- Modify: `docs/verification.md`

**Interfaces:**
- Consumes: the Task 1 and Task 2 parameter contracts.
- Produces: user-facing response expectations and recorded validation evidence.

- [ ] **Step 1: Update the operation guide**

Replace the old `alpha=0.2`/`1800 raw-unit/s` response description with the new
values. Explain that the 30 Hz watchdog and all non-camera input rates remain
unchanged. Do not claim zero latency or physical-camera acceptance from an
automated video test.

- [ ] **Step 2: Run complete automated verification**

```powershell
.\.venv\Scripts\python.exe -m pytest -q
.\.venv\Scripts\python.exe -m compileall -q src tests
git diff --check
.\.venv\Scripts\python.exe -m l20_official camera-validate --hand both
.\.venv\Scripts\python.exe -m l20_official camera-smoke --hand left --video ".upstream\dex-retargeting\example\vector_retargeting\data\human_hand_video.mp4" --frames 600
```

Expected: zero test failures; both hands report `q16=16`; sample video reports
nonzero landmark and command frames, `moved=true`, `camera_alive=false`, and
`hardware_output=false`.

- [ ] **Step 3: Record exact evidence and commit**

Append the observed counts and parameter timing to `docs/verification.md`, then:

```powershell
git add docs/camera-dex-retargeting-usage.md docs/verification.md
git commit -m "docs: record low-latency camera verification"
```

- [ ] **Step 4: Push the preserved feature branch**

```powershell
git push -u origin codex/l20-low-latency-teleop
```

Expected: the remote branch points to the locally verified HEAD and the previous
default branch remains unchanged.
