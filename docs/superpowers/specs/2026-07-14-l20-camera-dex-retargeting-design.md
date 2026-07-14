# L20 Camera Dex-Retargeting Teleoperation Design

## Status

Approved feature intent on 2026-07-14. This written specification incorporates the dependency audit performed after approval, especially the Windows Pinocchio constraint.

## Goal

Add real-time monocular-camera finger teleoperation to the official L20 MuJoCo platform while preserving every existing manual, sample replay, tactile replay, UDP glove and optional ROS2 workflow.

The operator sees the live camera image with a 21-landmark point-line skeleton. The detected hand pose is retargeted by `dex-retargeting` to the official left or right L20 URDF and then passes through the existing arbitration, watchdog, smoothing and MuJoCo control chain.

This phase controls fingers only. MediaPipe wrist translation/orientation is diagnostic data and does not move the fixed L20 `base_link`.

## Pinned Sources

- `dexsuite/dex-retargeting` commit `3f56141bc8bd2760d5e452e382937269554ebb21`, package version `0.5.0`.
- MediaPipe `0.10.35` and `opencv-contrib-python==4.13.0.92`, using the supported Tasks `HandLandmarker` API in live/video processing rather than the legacy `mp.solutions` surface.
- MediaPipe model URL: `https://storage.googleapis.com/mediapipe-models/hand_landmarker/hand_landmarker/float16/1/hand_landmarker.task`; expected size `7,819,105` bytes and SHA-256 `fbc2a30080c3c557093b5ddfc334698132eb341044ccee322ccf8bcf3607cde1`.
- Existing official LinkerHand assets and commits remain unchanged.

## Dependency Decision

### Rejected: install dex-retargeting directly in the Windows `.venv`

`dex-retargeting 0.5.0` requires Pinocchio through the `pin` distribution. PyPI provides no Windows `pin` wheel for Python 3.12. Building Pinocchio inside the existing Windows setup would make installation fragile and would risk the already verified MuJoCo/Qt environment.

### Rejected: run the upstream SAPIEN example as a second simulator

This duplicates the URDF and renderer, adds a third interactive window, and creates avoidable joint-order and lifecycle problems.

### Selected: Windows camera frontend plus WSL retargeting service

The machine already has Ubuntu 22.04 under WSL with Python 3.10. The camera and MediaPipe stay in native Windows so `cv2.VideoCapture` works normally. A long-lived `wsl.exe` subprocess runs the actual `dex-retargeting` optimizer against the official L20 URDF and communicates through newline-delimited JSON over stdin/stdout.

The WSL environment is optional and isolated from `.venv`. A dedicated setup script installs `dex_retargeting==0.5.0`, `torch==2.13.0`, `pin==4.1.0` and `nlopt==2.10.0`, plus the exact transitive lock generated during implementation. Installation and validation are explicit; normal sample-data workflows never require WSL.

## Architecture

### New modules

- `camera_frames.py`: immutable camera, landmark, retarget request/result and diagnostics frames.
- `camera_capture.py`: OpenCV camera/video source, bounded latest-frame behavior and lifecycle.
- `hand_landmarker.py`: MediaPipe Tasks adapter, handedness filtering, MANO coordinate normalization and skeleton projection.
- `dex_service.py`: Windows-side WSL subprocess lifecycle, request sequence validation, timeout handling and q16 response parsing.
- `camera_teleop.py`: pipeline orchestration and conversion from named q16 output to `OfficialCommand20`.
- `wsl_retarget_service.py`: Linux-side stdin/stdout service using `RetargetingConfig`/`SeqRetargeting` and the L20 Vector config.
- `camera_overlay.py`: deterministic OpenCV skeleton drawing without opening its own GUI window.

### Modified modules

- `runtime.py`: add `input="camera"`, poll only the newest retarget result and feed it through the existing camera control mode.
- `frames.py` and `arbitration.py`: add a CAMERA mode using the same 150 ms watchdog and explicit arm behavior as glove control.
- `dashboard.py`: add a fifth `摄像头遥操` tab with the annotated RGB frame and diagnostics.
- `cli.py`: add camera options and validation commands.
- `pyproject.toml`: add a Windows `camera` optional dependency group without changing the default install.

## Data Flow

1. Native Windows OpenCV reads camera index or video path at a requested maximum of 30 FPS.
2. MediaPipe returns normalized image landmarks, world landmarks, handedness and confidence.
3. The adapter selects only the configured hand, subtracts landmark 0, estimates the wrist frame and applies the upstream right/left operator-to-MANO matrix.
4. The latest normalized `21x3` landmark frame is sent to the WSL service with a strictly increasing sequence and monotonic timestamp.
5. The service computes Vector reference values using the configured human landmark pairs and calls the actual dex-retargeting sequence optimizer.
6. The response contains named independent L20 joint angles, never an order-only array.
7. Windows validates exact q16 coverage, finite values and URDF limits, then converts q16 through `OfficialL20Mapper.to_command20()`.
8. `ControlArbiter` applies source selection, 30 Hz publication and the 150 ms watchdog. `CommandSmoother` limits the MuJoCo target slope to `600 raw-unit/s`.
9. `RuntimeSnapshot` carries the original camera frame, landmarks, command and diagnostics to the dashboard latest-value queue.

No camera or retargeting process can call the MuJoCo backend directly.

## L20 Vector Configuration

Separate left/right YAML files point to the existing official URDF. Both optimize only the 16 independent joints by exact name. URDF mimic metadata expands the other five revolute joints.

The initial vector pairs are:

| Human landmarks | L20 links |
|---|---|
| thumb CMC `1` → tip `4` | `thumb_link0` → `thumb_link5` |
| thumb MCP `2` → tip `4` | `thumb_link2` → `thumb_link5` |
| index MCP `5` → tip `8` | `index_link0` → `index_link4` |
| index PIP `6` → tip `8` | `index_link1` → `index_link4` |
| middle MCP `9` → tip `12` | `middle_link0` → `middle_link4` |
| middle PIP `10` → tip `12` | `middle_link1` → `middle_link4` |
| ring MCP `13` → tip `16` | `ring_link0` → `ring_link4` |
| ring PIP `14` → tip `16` | `ring_link1` → `ring_link4` |
| little MCP `17` → tip `20` | `little_link0` → `little_link4` |
| little PIP `18` → tip `20` | `little_link1` → `little_link4` |

Configuration validation rejects missing links, duplicate target joints, non-16 independent-joint coverage and output names that differ from the official q16 schema.

## GUI

The MuJoCo viewer remains a separate window. The existing Qt control station gains one tab and remains one process.

The camera tab contains:

- a live aspect-preserving RGB image;
- all 21 landmark points and standard palm/finger bone connections;
- detected handedness and confidence;
- capture FPS, landmark FPS, retarget FPS and end-to-end latency;
- camera/MediaPipe/WSL/optimizer status;
- tracking, armed, hold, stale and emergency-stop indicators;
- camera index or video source description.

No `cv2.imshow` window is used. Qt owns display and shutdown, avoiding three unrelated event loops.

## CLI

New commands and options:

```powershell
# Install/validate the isolated WSL optimizer environment
powershell -ExecutionPolicy Bypass -File scripts\setup_camera_wsl.ps1
.\.venv\Scripts\python.exe -m l20_official camera-validate --hand both

# Physical camera
.\.venv\Scripts\python.exe -m l20_official gui --hand right --input camera --camera 0

# Deterministic video smoke test
.\.venv\Scripts\python.exe -m l20_official camera-smoke --hand right --video data\camera_hand_sample.mp4 --frames 300
```

Camera dependencies install through `.[camera]`; the default `.[dev]` workflow remains usable without them.

## Safety and Failure Handling

- Handedness must match the selected robot hand. Mismatched hands are displayed but never control the model.
- Missing landmarks, stale WSL output, malformed JSON, non-finite q16, optimizer timeout or subprocess exit produces HOLD and DISARM within 150 ms.
- Reconnection never silently re-arms. The user must use the existing `武装遥操` control.
- Only one frame and one retarget result are retained; old frames are dropped to bound latency.
- A camera read failure is reported after a bounded retry count and shuts down capture cleanly.
- WSL stderr is collected into bounded diagnostics and cannot corrupt stdout protocol messages.
- The runtime continues to advertise `HARDWARE OUTPUT DISABLED`; no hardware publisher or bus API is added.

## Tests and Acceptance

Automated tests use synthetic frames, fixed 21-point landmarks, fake MediaPipe results, a fake retarget subprocess and recorded landmark JSONL. A physical camera is not required for the full suite.

Required acceptance evidence:

- All existing 154 tests remain green.
- Camera dependency import and CLI diagnostics are tested both installed and absent.
- Correct and wrong handedness cases are covered.
- Landmark normalization matches the upstream coordinate transforms.
- q16 is mapped only by name and round-trips through official command20.
- Latest-frame queues remain size one under producer overload.
- Camera/retarget loss invokes hold and disarm by 150 ms.
- Dashboard offscreen test verifies the fifth tab, image, 21 points, connections and diagnostics.
- WSL service contract has an integration test using recorded landmarks and both official L20 hands.
- Video smoke runs a finite number of frames, moves the URDF, exits zero and leaves no camera/dashboard/WSL child process.
- Manual, sample replay, tactile replay and UDP glove commands are re-run unchanged.

Physical-camera verification is a final manual smoke because camera availability cannot be assumed in CI. It must show the annotated live frame and corresponding L20 finger motion without applying wrist translation.

## Preserved Boundaries

- Branch `codex/official-l20-teleop-sensors` remains the verified sample/glove version.
- Existing `l20_sim` and `l20_official` command behaviors remain backward compatible.
- No arm IK, absolute wrist positioning, real-hardware output or camera-based tactile estimation is included.
