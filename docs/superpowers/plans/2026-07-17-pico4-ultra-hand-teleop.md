# PICO 4 Ultra Hand Teleoperation Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Add a local-only `pico` input mode that receives PICO 4 Ultra XR Hands joints over UDP and safely drives the simulated L20 without starting the camera or glove paths.

**Architecture:** A minimal Unity Android bridge uses PICO OpenXR and Unity XR Hands to serialize 26 joint positions into a versioned 340-byte datagram. Pure Python protocol, health, and geometry modules validate and retarget the stream into the existing `SourceFrame`/arbiter path; immutable diagnostics feed CLI and Qt without duplicating mapping logic.

**Tech Stack:** Python 3.10-3.12, pytest 8.4.1, NumPy 2.5.1, MuJoCo 3.10.0, PyQt5 5.15.11, Unity 2022.3.47f1, Unity XR Hands 1.4.0, PICO OpenXR Plugin 1.4.1 at `3aa3e62bff41df618529eeb60ff02c29a515dafe`, UDP/IPv4.

## Global Constraints

- Work only on local branch `codex/pico4-ultra-hand-tracking`; do not merge or push.
- `--input pico` must not start camera/MediaPipe/WSL, SpringVR/Miiglove, or the generic glove receiver.
- Preserve `SIMULATION ONLY / HARDWARE OUTPUT DISABLED` in every diagnostic and guide.
- Pose packets are exactly 340 bytes using `<8sBBHIQI78f`, magic `L20PICO\0`, version 1, and 26 XR Hands positions.
- Use local receive time for the 150 ms watchdog; never compare headset and PC monotonic clocks for safety.
- Default port is UDP 15030; discovery and pose traffic share the same socket.
- PICO mode defaults to first-valid-frame auto-arm, supports `--no-pico-auto-arm`, and never re-arms after manual DISARM or E-STOP.
- Every production behavior must be preceded by a focused failing test and an observed expected RED result.
- Reserved raw20 slots 11..14 remain 255 and all q16 values pass through `OfficialL20Mapper` limits.

---

### Task 1: Versioned PICO Protocol and UDP Receiver

**Files:**
- Create: `src/l20_official/pico_protocol.py`
- Create: `src/l20_official/pico_receiver.py`
- Create: `tests/official/test_pico_protocol.py`
- Create: `tests/official/test_pico_receiver.py`

**Interfaces:**
- Produces: `PICO_MAGIC`, `PICO_VERSION`, `PICO_PACKET_SIZE`, `PICO_JOINT_COUNT`, `PICO_DISCOVER`, `PICO_READY`.
- Produces: immutable `PicoHandFrame(sequence, hand, tracked, source_time_us, joint_mask, positions, received_at, source)`.
- Produces: `decode_pico_packet(data, *, received_at, source)` and test-only/publicly useful `encode_pico_packet(frame)`.
- Produces: `PicoUdpReceiver(host, port)` with `address`, `receive_once(timeout=...)`, context-manager and `close()` behavior.

- [ ] **Step 1: Write protocol RED tests**

Build a 26x3 finite tuple and assert the wished-for contract:

```python
frame = PicoHandFrame(7, "right", True, 123_456, (1 << 26) - 1, positions, 4.5, ("10.0.0.8", 53120))
payload = encode_pico_packet(frame)
assert len(payload) == 340
assert decode_pico_packet(payload, received_at=9.0, source=frame.source).sequence == 7
```

Also assert rejection of short/long data, wrong magic/version/hand, NaN/Inf, empty tracking mask and tracked frames missing required joints.

- [ ] **Step 2: Run protocol tests and verify RED**

Run `\.venv\Scripts\python.exe -m pytest tests\official\test_pico_protocol.py -q`.
Expected: import failure for missing `l20_official.pico_protocol`.

- [ ] **Step 3: Implement immutable frame and exact codec**

Use:

```python
PICO_PACKET = struct.Struct("<8sBBHIQI78f")
PICO_REQUIRED_MASK = sum(1 << index for index in REQUIRED_JOINT_INDICES)
```

Copy positions to a tuple of 26 `(x, y, z)` tuples in `__post_init__`; validate all integer ranges and finite values. Decode source hand `0 -> left`, `1 -> right`. For untracked frames allow a zero mask so tracking loss can be sent explicitly.

- [ ] **Step 4: Verify protocol GREEN**

Run the focused protocol file and expect zero failures.

- [ ] **Step 5: Write receiver RED tests**

Bind to `127.0.0.1:0`; verify binary pose receipt, timeout/nonblocking behavior, `L20_DISCOVER_V1` reply to the sender, ignoring unrelated ASCII, address reporting, close idempotence and bind-error propagation.

- [ ] **Step 6: Implement nonblocking receiver**

`receive_once()` reads one datagram. On discovery it sends `L20_READY_V1` to the source and returns `None`; on pose it calls `decode_pico_packet` with `time.perf_counter()` and the source endpoint. It never swallows malformed pose errors.

- [ ] **Step 7: Verify Task 1 and commit**

Run both focused files, then commit protocol, receiver and tests with `feat: add PICO hand UDP protocol`.

---

### Task 2: Health Monitor and Direct Position Retargeter

**Files:**
- Create: `src/l20_official/pico_frames.py`
- Create: `src/l20_official/pico_health.py`
- Create: `src/l20_official/pico_retargeting.py`
- Create: `tests/official/pico_packets.py`
- Create: `tests/official/test_pico_health.py`
- Create: `tests/official/test_pico_retargeting.py`

**Interfaces:**
- Produces: immutable `PicoHealth(total, valid, rejected, dropped, out_of_order, fps, frame_age_ms, stale, tracked, last_sequence, last_error, source)`.
- Produces: `PicoHealthMonitor(stale_seconds=0.150)` with `accept(frame)`, `reject(reason)`, `tracking_lost(frame)`, `snapshot(now)`.
- Produces: `PicoJointMetric(name, normalized, deadzone, saturated)` and `PicoRetargetResult(command, joints, finger_flexion, lateral)`.
- Produces: `PicoHandRetargeter(hand).map(frame)`.

- [ ] **Step 1: Write health RED tests**

Verify strictly increasing per-hand sequences, duplicate/out-of-order rejection, gap counting, rolling FPS, local receive-time age, 150 ms stale transition, tracked-false behavior and immutable snapshots.

- [ ] **Step 2: Run health tests and verify RED**

Expected import failure for missing `pico_health`.

- [ ] **Step 3: Implement the minimal monitor and verify GREEN**

Use a bounded deque of accepted `received_at` values. `snapshot(now)` must not mutate counters, and `stale` is true when no accepted tracked frame exists or age exceeds the threshold.

- [ ] **Step 4: Write retargeter RED tests from synthetic hands**

The test helper creates anatomical left/right open hands and curls selected chains. Assert:

```python
open_result = PicoHandRetargeter("right").map(open_frame)
fist_result = PicoHandRetargeter("right").map(fist_frame)
assert fist_result.finger_flexion[1] > open_result.finger_flexion[1] + 0.5
assert fist_result.command.values[11:15] == (255.0,) * 4
```

Cover each finger, four-finger side spread, thumb opposition, left/right mirror equivalence, official limits, missing required joints, hand mismatch, tracked false and degenerate palm geometry.

- [ ] **Step 5: Run retarget tests and verify RED**

Expected import failure or missing `PicoHandRetargeter`.

- [ ] **Step 6: Implement scale/pose-invariant geometry**

Construct palm basis from Wrist, Palm, IndexProximal and LittleProximal. Use normalized vectors, `atan2` for signed palm-plane lateral/opposition, out-of-plane proximal flexion, and clamped `acos` for inter-segment bends. Apply explicit deadzones and hand mirror signs, build q16 from the existing open raw20 reference, then pass through `OfficialL20Mapper.to_command20`.

- [ ] **Step 7: Publish metrics and verify GREEN**

Return 16 metrics in `SDK_URDF_JOINT_TO_SLOT` order. A metric is saturated when the requested q16 lies outside its URDF limit and deadzone reflects the pre-limit geometric input.

- [ ] **Step 8: Run Task 2 suites and commit**

Commit with `feat: retarget PICO hand joints to L20` after both focused files pass.

---

### Task 3: Runtime, Arbitration, CLI, and Exclusive Input

**Files:**
- Modify: `src/l20_official/frames.py`
- Modify: `src/l20_official/arbitration.py`
- Modify: `src/l20_official/runtime.py`
- Modify: `src/l20_official/cli.py`
- Modify: `src/l20_official/dashboard_model.py`
- Modify: `tests/official/test_arbitration.py`
- Modify: `tests/official/test_runtime.py`
- Modify: `tests/official/test_cli_official.py`
- Create: `tests/official/test_pico_runtime.py`

**Interfaces:**
- Adds: `ControlMode.PICO`, `RuntimeConfig.pico_host`, `pico_port`, `pico_auto_arm`, and `RuntimeSnapshot.pico`.
- Adds: CLI GUI flags `--pico-host`, `--pico-port`, `--pico-auto-arm/--no-pico-auto-arm`.
- Adds: `pico-listen --host --port --hand --count --timeout`.

- [ ] **Step 1: Write config, mode and CLI RED tests**

Assert `--input pico` is accepted, default host/port are `0.0.0.0:15030`, GUI defaults auto-arm only for PICO, invalid ports fail, `ControlMode.PICO` is watched, and DashboardState accepts the mode.

- [ ] **Step 2: Run focused tests and verify RED**

Run the three modified test files. Expected failures identify each missing enum/config/parser contract.

- [ ] **Step 3: Add minimal config and CLI wiring; verify GREEN**

Add PICO to existing explicit choice sets and to `WATCHDOG_MODES`. Do not refactor unrelated input paths.

- [ ] **Step 4: Write runtime exclusivity and safety RED tests**

Inject a fake `PicoUdpReceiver`. Assert PICO mode binds only it; `_start_camera` and `_start_springvr` remain inactive; generic glove receiver is absent. Test correct-hand mapping, wrong-hand ignore, first-valid-frame auto-arm, `--no-pico-auto-arm`, tracked loss DISARM, malformed mapping DISARM, 150 ms watchdog, manual DISARM disabling future auto-arm, E-STOP behavior and cleanup.

- [ ] **Step 5: Run runtime tests and verify RED**

Expected: `OfficialRuntime` has no PICO receiver lifecycle.

- [ ] **Step 6: Implement runtime polling and immutable feedback**

Bind receiver only when `config.input == "pico"`. Drain all available datagrams each loop, keep the newest valid selected-hand frame, update health for every outcome, retarget and ingest `SourceFrame(now, sequence, "pico", hand, command)`. On tracking loss or errors call DISARM. Publish `PicoFeedback` in `RuntimeSnapshot.pico`.

- [ ] **Step 7: Implement `pico-listen` and verify exit semantics**

Discovery-only packets do not increment pose count. A timeout exits 1 with `hardware_output=false`; valid selected-hand frames print diagnostics and exit 0 after `--count`.

- [ ] **Step 8: Verify Task 3 and commit**

Run all arbitration/runtime/CLI/PICO runtime files and commit with `feat: integrate exclusive PICO input mode`.

---

### Task 4: PICO Dashboard Feedback

**Files:**
- Modify: `src/l20_official/dashboard.py`
- Modify: `tests/official/test_dashboard_qt.py`

**Interfaces:**
- Consumes: immutable `PicoFeedback` from Task 3.
- Produces: a `PICO 头显` tab with connection, stream, mapping and safety status.

- [ ] **Step 1: Write Qt construction RED tests**

Assert the tab exists, contains labels for endpoint/FPS/frame age/valid joints/counters, five finger summaries, target/actual q16 and safety state, and does not show SpringVR launch or camera preview controls.

- [ ] **Step 2: Run offscreen Qt test and verify RED**

Run with `$env:QT_QPA_PLATFORM='offscreen'` and expect missing PICO widget attributes.

- [ ] **Step 3: Add a focused PICO page**

Follow the existing SpringVR page conventions but keep it smaller: connection group, five read-only finger rows, q16 group, integrity/status text. Do not put retarget math in Qt.

- [ ] **Step 4: Write update RED tests**

Feed ready, searching, wrong-hand, tracking-lost, stale and saturated feedback. Assert explicit Chinese next-step wording and correct ARM button state.

- [ ] **Step 5: Implement rendering and verify GREEN**

`update_pico()` only formats feedback values. `update_control_state()` combines arbiter state with current PICO readiness; E-STOP always disables ARM.

- [ ] **Step 6: Commit dashboard work**

Run the full dashboard Qt file and commit with `feat: visualize PICO hand tracking`.

---

### Task 5: Unity/PICO Headset Bridge Project

**Files:**
- Create: `pico_unity_bridge/Packages/manifest.json`
- Create: `pico_unity_bridge/Packages/packages-lock.json` only if generated by an installed Unity Editor
- Create: `pico_unity_bridge/ProjectSettings/ProjectVersion.txt`
- Create: `pico_unity_bridge/Assets/L20Pico/PicoHandPacket.cs`
- Create: `pico_unity_bridge/Assets/L20Pico/PicoHandUdpBridge.cs`
- Create: `pico_unity_bridge/Assets/L20Pico/PicoBridgeBootstrap.cs`
- Create: `pico_unity_bridge/Assets/L20Pico/Editor/PicoProjectConfigurator.cs`
- Create: `pico_unity_bridge/Assets/L20Pico/Tests/PicoHandPacketTests.cs`
- Create: `tests/official/test_pico_unity_bridge.py`

**Interfaces:**
- `PicoHandPacket.Encode(XRHand hand, byte handedness, uint sequence, ulong sourceTimeUs)` returns exactly 340 bytes matching Python.
- `PicoHandUdpBridge` listens for `L20_READY_V1`, discovers by broadcasting `L20_DISCOVER_V1`, subscribes to `updatedHands`, and sends both tracked hands to the discovered host.
- `PicoBridgeBootstrap` auto-creates the bridge before the first scene.
- Editor menu `L20 PICO/Configure Android Project` sets Android package and PICO hand features.

- [ ] **Step 1: Write Python static-contract RED tests**

Parse the future C# sources and manifest. Assert the exact magic, struct size, 26-joint loop, version, discovery strings, pinned Git SHA, XR Hands 1.4.0, Unity version, package id, Dynamic update filter and pause/dispose behavior.

- [ ] **Step 2: Run static tests and verify RED**

Expected: `pico_unity_bridge` files are missing.

- [ ] **Step 3: Create the pinned Unity package manifest**

Use:

```json
"com.unity.xr.openxr.picoxr": "https://github.com/Pico-Developer/PICO-Unity-OpenXR-SDK.git#3aa3e62bff41df618529eeb60ff02c29a515dafe",
"com.unity.xr.hands": "1.4.0",
"com.unity.xr.management": "4.4.0"
```

Do not copy PICO SDK files into this project.

- [ ] **Step 4: Implement the exact packet encoder first**

Use `BinaryWriter` over a pre-sized `MemoryStream(340)`. Write fixed little-endian primitives, XR joints `Wrist` through `LittleTip`, a valid mask, and zero coordinates only for unavailable joints. Include NUnit edit-mode golden tests for length/header/offsets.

- [ ] **Step 5: Implement discovery and XRHandSubsystem lifecycle**

Use one nonblocking UDP client with broadcast enabled. Subscribe/unsubscribe when a running subsystem appears/disappears, send only on `UpdateType.Dynamic`, keep separate left/right sequences, and never block the Unity main thread. Pause/quit closes the socket.

- [ ] **Step 6: Implement bootstrap/status and editor configuration**

Bootstrap an XR-ready camera/status text only when absent. Configurator sets Android target, package id, Internet permission through Unity/PICO build processing, PICO OpenXR feature enabled, hand tracking enabled, `HandsOnly`, and high-frequency hand tracking.

- [ ] **Step 7: Run static tests and available Unity validation**

If a matching Unity Editor exists, run edit-mode tests and a batch Android development build. If none exists, record that limitation and run Python contract tests plus a C# syntax build against test stubs if the local .NET SDK is available.

- [ ] **Step 8: Commit Unity bridge**

Commit with `feat: add PICO headset Unity bridge` only after the available build/static evidence is clean.

---

### Task 6: Documentation, Replay, Full Verification, and Review

**Files:**
- Create: `docs/pico4-ultra-hand-teleop-usage.md`
- Create: `data/pico_hand_sample.bin`
- Modify: `README.md`
- Modify: `docs/verification.md`
- Modify: `.gitignore` if Unity-generated folders need explicit exclusion

**Interfaces:**
- Documents headset prerequisites, Unity configuration/build/install, Windows command, firewall/LAN checks, operation, safety, diagnostics and troubleshooting.

- [ ] **Step 1: Add deterministic replay/golden packet**

Generate it through the tested Python encoder, then verify decoding, selected hand and mapping. Keep the file small and include its SHA-256 in the guide or verification record.

- [ ] **Step 2: Write the complete Chinese operating guide**

Include exact commands:

```powershell
.\.venv\Scripts\python.exe -m l20_official pico-listen --host 0.0.0.0 --port 15030 --hand right --count 100 --timeout 5
.\.venv\Scripts\python.exe -m l20_official gui --hand right --input pico --pico-host 0.0.0.0 --pico-port 15030 --viewer --dashboard --real-time --frames 0
```

State same-LAN requirements, PICO OS 5.13.0+, Hands Only/60 Hz settings, Android build/install steps, first-frame auto-arm, optional no-auto-arm, 150 ms HOLD behavior and `hardware_output=false`.

- [ ] **Step 3: Update root README with a third peer input mode**

Keep camera and SpringVR instructions intact. Add `pico` to the comparison table/data flow and make mutual exclusivity explicit.

- [ ] **Step 4: Run focused PICO verification**

Run all `test_pico_*` files, CLI/runtime/arbitration/dashboard tests, golden packet decode/mapping, and any available Unity tests/build. Record exact counts and limitations.

- [ ] **Step 5: Run full regression and model validation**

```powershell
$env:QT_QPA_PLATFORM='offscreen'
.\.venv\Scripts\python.exe -m pytest -q
.\.venv\Scripts\python.exe -m l20_official validate --hand both
git diff --check
```

Expected: zero failures; both hands report `ok=true` and `hardware_output=false`; no whitespace errors.

- [ ] **Step 6: Perform requirement-by-requirement self-review**

Check the design sections for protocol, direct mapping, exclusivity, safety, CLI, UI, Unity project, docs, no hardware output, local-only branch and no upload. Inspect `git diff gloves/main...HEAD` and `git status`.

- [ ] **Step 7: Request code review and address findings**

Provide reviewer with base `0407a55`, current HEAD, the design spec and this plan. Fix every Critical/Important issue with a new RED/GREEN test cycle and re-run verification.

- [ ] **Step 8: Final local commit and handoff**

Commit docs/verification/final fixes. Confirm branch name, clean status, no merge commit into `main`, and no new remote branch. Deliver the operation guide and distinguish automated validation from the user-required physical PICO acceptance.
