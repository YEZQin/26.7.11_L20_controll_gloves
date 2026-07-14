# L20 Visible Camera Pipeline Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Make camera/video landmarks immediately visible in a separate window and prove that valid hand data drives the official L20 MuJoCo hand.

**Architecture:** Keep camera ownership on Windows, start dex-retargeting asynchronously in WSL, and fan each display frame out to the existing tab plus one Qt preview window. Extend finite video smoke results with landmark and command counts.

**Tech Stack:** Python 3.12, PyQt5, OpenCV, MediaPipe Tasks, multiprocessing, WSL Ubuntu 22.04, dex-retargeting, MuJoCo, pytest.

## Global Constraints

- Keep official L20 URDF/q16 name mapping and hardware output disabled.
- Preserve 150 ms runtime watchdog and explicit arm behavior for physical camera input.
- Use the pinned upstream sample video already installed under `.upstream/dex-retargeting`.

---

### Task 1: Independent preview window

**Files:** `src/l20_official/dashboard_model.py`, `src/l20_official/dashboard.py`, `src/l20_official/runtime.py`, `tests/official/test_dashboard_qt.py`

- [ ] Add a failing Qt test asserting camera mode creates and shows `CameraPreviewWindow` before a frame arrives.
- [ ] Add a failing test asserting one `CameraDisplayFrame` updates both preview and camera tab.
- [ ] Pass the runtime input mode into `DashboardState` and implement the minimal preview window.
- [ ] Run `python -m pytest tests/official/test_dashboard_qt.py -q` and require zero failures.

### Task 2: Non-blocking WSL startup

**Files:** `src/l20_official/dex_service.py`, `src/l20_official/camera_teleop.py`, `tests/official/test_dex_service.py`, `tests/official/test_camera_teleop.py`

- [ ] Add failing tests for `ready=False` during background startup, cancellation-safe close, and `OPTIMIZER_STARTING` display without `request()`.
- [ ] Implement `start_background()`, a cancellation event, and a truthful `ready` property.
- [ ] Start WSL in the background after camera/MediaPipe construction and publish preview frames immediately.
- [ ] Run the two focused test modules and require zero failures.

### Task 3: Video and camera acceptance commands

**Files:** `src/l20_official/runtime.py`, `src/l20_official/cli.py`, `tests/official/test_runtime.py`, `tests/official/test_camera_cli.py`, `docs/camera-dex-retargeting-usage.md`

- [ ] Add failing tests for landmark/command counters and `--camera-auto-arm` propagation.
- [ ] Count display frames with 21 landmarks and frames containing a camera command.
- [ ] Print those counters from `camera-smoke` and add the visual video/camera one-line commands.
- [ ] Run the focused tests and require zero failures.

### Task 4: End-to-end verification and commit

- [ ] Run all pytest tests.
- [ ] Run `camera-validate --hand both`.
- [ ] Run the pinned left-hand sample video for at least 120 frames and require `landmark_frames>0`, `command_frames>0`, and `moved=true`.
- [ ] Launch camera 0, verify the independent preview and nonzero capture FPS before WSL readiness, then verify 21-point overlay when a matching hand is visible.
- [ ] Run `git diff --check`, review the diff, and commit the implementation.
