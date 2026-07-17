# Unified Low-Latency README Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Publish the already-integrated L20 camera low-latency strategy from the unified repository with accurate initialization, safety-state, and verification documentation.

**Architecture:** Keep `gloves/main` as the integration base because it already contains the two low-latency code commits and all SpringVR/SDK work. Port only the missing low-latency documentation, extend the unified README in place, then verify and fast-forward the unified remote without force-pushing.

**Tech Stack:** Markdown, Git, PowerShell, Python 3.12, pytest, `l20_official` CLI.

## Global Constraints

- Preserve SpringVR, Miiglove SDK, replay, camera, MuJoCo, and unified README content.
- Do not change Python control code or safety parameters in this release task.
- Keep `hardware_output=false`; do not enable CAN/ROS2 hardware writes.
- Publish with a non-force fast-forward push to `gloves/main`.
- Preserve `codex/l20-low-latency-teleop` as the original low-latency history branch.

---

### Task 1: Port the low-latency documentation record

**Files:**
- Modify: `docs/camera-dex-retargeting-usage.md`
- Modify: `docs/verification.md`

**Interfaces:**
- Consumes: low-latency commits `516e71d`, `1924f24`, and verification commit `da8efb0`
- Produces: documentation that states `low_pass_alpha=0.35`, camera-only `3000 raw-unit/s`, 85 ms full command travel, and the recorded 397-test/video evidence

- [ ] **Step 1: Apply the documentation-only verification commit**

Run:

```powershell
git cherry-pick da8efb0
```

Expected: the two documentation files update without changing source code; if context conflicts, preserve the unified file and apply the two documented changes manually.

- [ ] **Step 2: Confirm the low-latency statements are present**

Run:

```powershell
rg -n "low_pass_alpha=0.35|3000 raw-unit/s|397 passed|command_frames=595" docs
```

Expected: all four markers appear in the camera usage and verification records.

### Task 2: Document camera initialization and startup safety states

**Files:**
- Modify: `README.md`

**Interfaces:**
- Consumes: `scripts/setup_windows.ps1`, `scripts/setup_camera_wsl.ps1`, `camera-validate`, camera GUI status labels
- Produces: copy-pasteable first-run commands plus precise `DISARMED`, `ARMED`, and `HOLD` explanations

- [ ] **Step 1: Add the complete first-run sequence**

Under `方式二：相机手势遥操`, document this exact order:

```powershell
$Python312 = py -3.12 -c "import sys; print(sys.executable)"
powershell -ExecutionPolicy Bypass -File scripts\setup_windows.ps1 -PythonPath $Python312
powershell -ExecutionPolicy Bypass -File scripts\setup_camera_wsl.ps1
.\.venv\Scripts\python.exe -m l20_official camera-validate --hand both
```

- [ ] **Step 2: Add the startup state and recovery table**

Document that startup `DISARMED` waits for camera, matching hand, 21 landmarks, WSL readiness, and the first q16 command; default auto-arm occurs only once on the first valid optimization result. Explain that `HOLD` freezes the last safe pose after a 150 ms command timeout, tracking loss, wrong hand, optimizer error, or user action; recovery requires `WSL READY`, `TRACKING`, correct hand, then ARM/continue.

- [ ] **Step 3: Preserve the user-oriented common commands**

Run:

```powershell
rg -n "本机常用命令|setup_camera_wsl|camera-validate|--input camera|--input springvr" README.md
```

Expected: the unified camera and glove common commands remain present and the new initialization commands are searchable.

### Task 3: Verify and publish the unified release

**Files:**
- Verify: `README.md`
- Verify: `docs/camera-dex-retargeting-usage.md`
- Verify: `docs/verification.md`

**Interfaces:**
- Consumes: the documentation commits from Tasks 1 and 2
- Produces: tested branch `codex/unified-low-latency-readme` and fast-forwarded `gloves/main`

- [ ] **Step 1: Run Markdown marker/link checks**

Run a Python script that asserts all required README markers exist, every relative Markdown link resolves, and fenced code blocks are balanced.

Expected: exit code 0 with the number of checked relative links.

- [ ] **Step 2: Run the complete regression suite**

Run:

```powershell
$env:PYTHONPATH="$PWD\src"
$env:QT_QPA_PLATFORM='offscreen'
& 'D:\yezq\26.7.11_L20_controll\.venv\Scripts\python.exe' -m pytest -q
```

Expected: all 443 tests pass.

- [ ] **Step 3: Run model and camera environment validation**

Run:

```powershell
.\.venv\Scripts\python.exe -m l20_official validate --hand both
.\.venv\Scripts\python.exe -m l20_official camera-validate --hand both
```

Expected: both L20 hands validate, both camera optimizers return `q16=16`, and every result reports `hardware_output=false`.

- [ ] **Step 4: Commit and publish without force**

Fetch `gloves/main`, confirm it has not moved from the integration base, push the feature branch, then fast-forward `HEAD:main`.

Expected: the unified remote reports the new commit at `main`; the original low-latency branch remains available.
