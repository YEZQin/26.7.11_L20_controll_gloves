# Official L20 Teleop and Sensor GUI Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Add an official-document-compatible L20 control station with verified URDF/MJCF mapping, five-finger tactile visualization, and safe real-time data-glove teleoperation while preserving the existing `l20_sim` platform.

**Architecture:** Add a sibling `l20_official` package that composes the tested `l20_sim` model and MuJoCo backend. A typed frame pipeline converts GUI, replay, UDP glove, and optional ROS2 inputs into one arbitrated official raw20 command; a separate Qt dashboard process exchanges latest-value snapshots and reliable safety events with the simulation. Official source conflicts are surfaced by validation and resolved by the SDK-range-to-URDF mapping documented in the approved spec.

**Tech Stack:** Python 3.10–3.12, MuJoCo 3.10.0, PyQt5 5.15.11, pyqtgraph 0.14.0, NumPy 2.5.1, optional ROS2 `rclpy`, pytest 8.4.1, standard-library UDP/JSON/gzip/multiprocessing.

## Global Constraints

- Work only on `codex/official-l20-teleop-sensors`; preserve `feature/l20-sim-platform` and all `src/l20_sim` source files.
- Keep the existing `l20-sim` CLI and its 99-test baseline working.
- Pin SDK data to `linkerhand-ros2-sdk` commit `5f4f36c660843f7fc26990348d49b402ed9fac48`.
- Pin model data to `linkerhand-sim` commit `539f03b2a96bd1456db0b5ff2abeee14326207d2`.
- Use official URDF topology/limits/mimic as model authority and official MJCF only as the MuJoCo runtime description.
- Default thumb mapping is `sdk_urdf`: slot 5 → `thumb_joint0`, slot 10 → `thumb_joint1`, slot 0 → `thumb_joint2`, slot 15 → `thumb_joint3`.
- Preserve `legacy_sim` thumb mapping only for conflict reports; never select it silently.
- L20 tactile input is five `12×6` fingertip matrices. Palm pressure is unavailable unless a source explicitly supplies `palm_matrix`.
- Hardware, CAN, RS485 and EtherCAT outputs remain disabled.
- Glove watchdog timeout is 150 ms; continuous control publication is capped at 30 Hz.
- MuJoCo acceptance remains `<0.1 rad/s` settled velocity, `<0.02 rad` q16 RMS error and `<0.001 rad` dynamic soft-limit tolerance.

---

## File Structure

- `src/l20_official/manifest.py`: load and validate pinned upstream facts.
- `src/l20_official/protocol.py`: official raw20/arc20/q16/q21 types and conversions.
- `src/l20_official/frames.py`: source, glove, tactile, state and safety event dataclasses.
- `src/l20_official/arbitration.py`: active-source selection, rate cap, watchdog, hold and e-stop.
- `src/l20_official/glove.py`: calibration, UDP decode, named-joint retargeting and JSONL replay.
- `src/l20_official/tactile.py`: matrix validation, summaries, replay and MuJoCo contact projection.
- `src/l20_official/dashboard_model.py`: GUI-independent dashboard state reducers.
- `src/l20_official/dashboard.py`: Qt control, trajectory, tactile and diagnostics tabs.
- `src/l20_official/runtime.py`: simulation/dashboard orchestration and process queues.
- `src/l20_official/ros2_bridge.py`: optional official Topic adapters.
- `src/l20_official/vision.py`: explicit unconfigured/optional vision contract.
- `src/l20_official/cli.py`: `l20-official` entrypoint.
- `config/official_l20_manifest.json`: pinned paths, hashes, slots, ranges, Topics and conflict evidence.

### Task 1: Scaffold the preserved official package and validate the manifest

**Files:**
- Create: `src/l20_official/__init__.py`
- Create: `src/l20_official/__main__.py`
- Create: `src/l20_official/manifest.py`
- Create: `config/official_l20_manifest.json`
- Create: `tests/official/test_manifest.py`
- Modify: `pyproject.toml`

**Interfaces:**
- Consumes: `l20_sim.paths.urdf_path`, `l20_sim.paths.mjcf_path`, pinned repository assets.
- Produces: `OfficialManifest.load()`, `OfficialManifest.validate(hand) -> ManifestReport`.

- [ ] **Step 1: Write the failing manifest tests**

```python
def test_manifest_pins_current_official_commits():
    manifest = OfficialManifest.load()
    assert manifest.sdk_commit == "5f4f36c660843f7fc26990348d49b402ed9fac48"
    assert manifest.sim_commit == "539f03b2a96bd1456db0b5ff2abeee14326207d2"

@pytest.mark.parametrize("hand", ["left", "right"])
def test_manifest_validates_official_assets_and_reports_thumb_conflict(hand):
    report = OfficialManifest.load().validate(hand)
    assert report.ok
    assert report.revolute_count == 21
    assert report.mimic_count == 5
    assert report.mesh_count == 27
    assert report.mapping_profile == "sdk_urdf"
    assert report.upstream_conflicts == ("thumb slots 5/10 differ in legacy_sim",)
```

- [ ] **Step 2: Run the tests and verify the missing-package failure**

Run: `.\.venv\Scripts\python.exe -m pytest tests/official/test_manifest.py -q`  
Expected: collection fails because `l20_official` does not exist.

- [ ] **Step 3: Add the exact manifest data**

```json
{
  "sdk": {"commit": "5f4f36c660843f7fc26990348d49b402ed9fac48"},
  "sim": {"commit": "539f03b2a96bd1456db0b5ff2abeee14326207d2"},
  "asset_sha256": {
    "left_urdf": "46fbf79bb4980604745f0781163c3ed8fdf371b9de750c39735aee9b9e061463",
    "right_urdf": "27e2eddb72a6bcd8c79ee703f4992dc063e69e22991412f9b8d75ef789896ba2",
    "left_mjcf": "2b162f6d90ce92beda1773a5b177e0f59af6676d6834cb1cc282de9761707037",
    "right_mjcf": "96d783d833d529b512e1dcffac1e3259dcf9f65974f25a5eb3cd2e8199f5f653"
  },
  "mapping_profile": "sdk_urdf",
  "thumb_mapping": {"5": "thumb_joint0", "10": "thumb_joint1", "0": "thumb_joint2", "15": "thumb_joint3"},
  "legacy_sim_thumb_mapping": {"10": "thumb_joint0", "5": "thumb_joint1", "0": "thumb_joint2", "15": "thumb_joint3"},
  "tactile_shape": [12, 6],
  "topics": {
    "raw_command": "/cb_{hand}_hand_control_cmd",
    "arc_command": "/cb_{hand}_hand_control_cmd_arc",
    "state": "/cb_{hand}_hand_state",
    "matrix": "/cb_{hand}_hand_matrix_touch",
    "mass": "/cb_{hand}_hand_matrix_touch_mass"
  }
}
```

- [ ] **Step 4: Implement strict manifest loading and validation**

```python
@dataclass(frozen=True, slots=True)
class ManifestReport:
    ok: bool
    hand: str
    revolute_count: int
    mimic_count: int
    mesh_count: int
    mapping_profile: str
    upstream_conflicts: tuple[str, ...]

class OfficialManifest:
    @classmethod
    def load(cls, path: Path | None = None) -> "OfficialManifest":
        source = path or project_root() / "config" / "official_l20_manifest.json"
        return cls(json.loads(source.read_text(encoding="utf-8")))

    def validate(self, hand: str) -> ManifestReport:
        urdf = validate_l20_model(urdf_path(hand))
        mjcf = validate_l20_mjcf(mjcf_path(hand), urdf)
        if self.mapping_profile != "sdk_urdf":
            raise ValueError("official mapping_profile must be sdk_urdf")
        return ManifestReport(True, hand, len(urdf.revolute), len(urdf.mimics),
                              len(urdf.mesh_paths), self.mapping_profile,
                              ("thumb slots 5/10 differ in legacy_sim",))
```

Add `l20-official = "l20_official.cli:main"` and package the manifest through setuptools data files.

- [ ] **Step 5: Run focused and legacy tests**

Run: `.\.venv\Scripts\python.exe -m pytest tests/official/test_manifest.py tests/test_model.py tests/test_mjcf.py -q`  
Expected: PASS.

- [ ] **Step 6: Commit**

```powershell
git add pyproject.toml config/official_l20_manifest.json src/l20_official tests/official/test_manifest.py
git commit -m "feat: add pinned official L20 manifest"
```

### Task 2: Implement SDK-consistent raw20 and arc20 mapping

**Files:**
- Create: `src/l20_official/protocol.py`
- Create: `tests/official/test_protocol.py`

**Interfaces:**
- Consumes: `OfficialManifest`, `UrdfModel`, SDK left/right min/max/direction arrays.
- Produces: `OfficialCommand20`, `OfficialArc20`, `OfficialL20Mapper.to_arc20()`, `to_q16()`, `to_q21()`, `to_command20()`.

- [ ] **Step 1: Write golden tests for the conflict-resolved mapping**

```python
def test_sdk_urdf_thumb_mapping_matches_ranges_and_urdf():
    mapper = OfficialL20Mapper.for_hand("left")
    command = OfficialCommand20.from_values([0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 255, 255, 255, 255, 15, 16, 17, 18, 19])
    arc = mapper.to_arc20(command)
    q16 = mapper.to_q16(command)
    assert q16["thumb_joint0"] == pytest.approx(arc.values[5])
    assert q16["thumb_joint1"] == pytest.approx(arc.values[10])
    assert q16["thumb_joint2"] == pytest.approx(arc.values[0])
    assert q16["thumb_joint3"] == pytest.approx(arc.values[15])

def test_legacy_sim_conflict_is_reported_not_selected():
    mapper = OfficialL20Mapper.for_hand("right")
    assert mapper.profile == "sdk_urdf"
    assert mapper.conflicts[0].slots == (5, 10)
```

Add parameterized tests that copy the SDK `l20_l_min/max/derict` and `l20_r_min/max/derict` arrays exactly and compare all 20 raw-to-arc results at raw values 0, 127.5 and 255.

- [ ] **Step 2: Run and observe the old thumb mapping failure**

Run: `.\.venv\Scripts\python.exe -m pytest tests/official/test_protocol.py -q`  
Expected: FAIL because `OfficialL20Mapper` is absent.

- [ ] **Step 3: Implement immutable raw20/arc20 values**

```python
@dataclass(frozen=True, slots=True)
class OfficialCommand20:
    values: tuple[float, ...]

    @classmethod
    def from_values(cls, values: Iterable[Real]) -> "OfficialCommand20":
        data = tuple(float(value) for value in values)
        if len(data) != 20 or not all(math.isfinite(value) for value in data):
            raise ValueError("official L20 command requires 20 finite values")
        data = tuple(min(255.0, max(0.0, value)) for value in data)
        return cls(data[:11] + (255.0, 255.0, 255.0, 255.0) + data[15:])
```

- [ ] **Step 4: Implement range conversion and named mapping**

```python
SDK_URDF_JOINT_TO_SLOT = {
    "thumb_joint0": 5, "thumb_joint1": 10, "thumb_joint2": 0, "thumb_joint3": 15,
    "index_joint0": 6, "index_joint1": 1, "index_joint2": 16,
    "middle_joint0": 7, "middle_joint1": 2, "middle_joint2": 17,
    "ring_joint0": 8, "ring_joint1": 3, "ring_joint2": 18,
    "little_joint0": 9, "little_joint1": 4, "little_joint2": 19,
}

def to_q16(self, command: OfficialCommand20) -> dict[str, float]:
    arc = self.to_arc20(command)
    return {name: arc.values[slot] for name, slot in SDK_URDF_JOINT_TO_SLOT.items()}
```

Validate every selected arc value against the same named URDF joint limit. Expand q21 only through parsed URDF mimic metadata.

- [ ] **Step 5: Run official protocol and existing mapping tests**

Run: `.\.venv\Scripts\python.exe -m pytest tests/official/test_protocol.py tests/test_protocol.py tests/test_mapping.py -q`  
Expected: all PASS; old `l20_sim.L20Mapper` behavior remains unchanged.

- [ ] **Step 6: Commit**

```powershell
git add src/l20_official/protocol.py tests/official/test_protocol.py
git commit -m "feat: add SDK-consistent official L20 mapping"
```

### Task 3: Add typed source frames and safety arbitration

**Files:**
- Create: `src/l20_official/frames.py`
- Create: `src/l20_official/arbitration.py`
- Create: `tests/official/test_arbitration.py`

**Interfaces:**
- Produces: `SourceFrame`, `SafetyEvent`, `ControlMode`, `ControlArbiter.select_mode()`, `ingest()`, `tick()`.

- [ ] **Step 1: Write priority, takeover and watchdog tests**

```python
def test_only_selected_source_can_drive():
    arbiter = ControlArbiter(open_command(), watchdog_seconds=0.150)
    arbiter.select_mode(ControlMode.GLOVE, now=1.0)
    assert not arbiter.ingest(frame("manual", 1.01, closed_command()))
    assert arbiter.ingest(frame("glove", 1.02, closed_command()))
    assert arbiter.tick(1.03).command == closed_command()

def test_glove_watchdog_holds_and_disarms():
    arbiter = armed_glove_arbiter(last_frame_at=1.0)
    result = arbiter.tick(1.151)
    assert result.hold
    assert not result.armed

def test_estop_has_priority_over_new_frames():
    arbiter = armed_glove_arbiter(last_frame_at=1.0)
    arbiter.handle(SafetyEvent.ESTOP, now=1.01)
    assert not arbiter.ingest(frame("glove", 1.02, closed_command()))
    assert arbiter.tick(1.03).estopped
```

- [ ] **Step 2: Run and verify missing APIs**

Run: `.\.venv\Scripts\python.exe -m pytest tests/official/test_arbitration.py -q`  
Expected: FAIL during import.

- [ ] **Step 3: Implement frame and event types**

```python
class ControlMode(str, Enum):
    MANUAL = "manual"
    PRESET = "preset"
    CSV = "csv"
    GLOVE = "glove"
    ROS2 = "ros2"

@dataclass(frozen=True, slots=True)
class SourceFrame:
    timestamp: float
    sequence: int
    source: str
    hand: str
    command: OfficialCommand20
```

- [ ] **Step 4: Implement explicit arbitration**

Use separate state for selected mode, armed, hold, estop, last valid frame and last emitted time. `tick()` emits at most every `1/30` second, rejects timestamps or sequences that do not increase per source, and returns hold after 150 ms for armed glove mode.

```python
if self.estopped:
    return ControlDecision(self.last_command, hold=True, estopped=True, armed=False)
if self.mode is ControlMode.GLOVE and now - self.last_frame_at > self.watchdog_seconds:
    self.armed = False
    return ControlDecision(self.last_command, hold=True, estopped=False, armed=False)
```

- [ ] **Step 5: Run tests and commit**

Run: `.\.venv\Scripts\python.exe -m pytest tests/official/test_arbitration.py tests/test_trajectory.py -q`  
Expected: PASS.

```powershell
git add src/l20_official/frames.py src/l20_official/arbitration.py tests/official/test_arbitration.py
git commit -m "feat: add safe official L20 source arbitration"
```

### Task 4: Add data-glove UDP, calibration and deterministic replay

**Files:**
- Create: `src/l20_official/glove.py`
- Create: `tests/official/test_glove.py`
- Create: `data/glove_sample.jsonl`

**Interfaces:**
- Produces: `GloveFrame`, `GloveCalibration`, `decode_glove_datagram()`, `GloveRetargeter`, `UdpGloveReceiver`, `GloveReplay`.

- [ ] **Step 1: Write raw, named-joint and malformed-frame tests**

```python
def test_command20_datagram_preserves_raw_frame():
    frame = decode_glove_datagram(json.dumps({
        "timestamp": 1.25, "sequence": 7, "hand": "right",
        "mode": "command20", "joints": list(range(20)),
        "palm_pose": [0, 0, 0, 0, 0, 0, 1]
    }).encode())
    assert frame.raw_joints == tuple(float(i) for i in range(20))
    assert frame.palm_pose.quaternion == (0.0, 0.0, 0.0, 1.0)

def test_named_joints_require_names_and_calibration():
    with pytest.raises(ValueError, match="joint_names"):
        decode_glove_datagram(named_payload_without_names())
```

Add UDP localhost integration using an ephemeral port and assert a sent packet is received within one second. Add replay equality asserting the sample JSONL produces the identical command sequence twice.

- [ ] **Step 2: Run and verify failure**

Run: `.\.venv\Scripts\python.exe -m pytest tests/official/test_glove.py -q`  
Expected: FAIL because glove module is missing.

- [ ] **Step 3: Implement strict decoding**

```python
def decode_glove_datagram(payload: bytes) -> GloveFrame:
    data = json.loads(payload.decode("utf-8"))
    timestamp = finite_float(data["timestamp"], "timestamp")
    sequence = non_negative_int(data["sequence"], "sequence")
    hand = require_choice(data["hand"], {"left", "right"}, "hand")
    mode = require_choice(data["mode"], {"command20", "named_joints"}, "mode")
    joints = finite_tuple(data["joints"], "joints")
    if mode == "command20" and len(joints) != 20:
        raise ValueError("command20 glove frame requires 20 joints")
    if mode == "named_joints" and len(data.get("joint_names", ())) != len(joints):
        raise ValueError("named_joints frame requires matching joint_names")
    return GloveFrame(timestamp, sequence, hand, mode, joints,
                      tuple(data.get("joint_names", ())), parse_palm_pose(data.get("palm_pose")))
```

- [ ] **Step 4: Implement calibration and replay**

`GloveCalibration` stores per-name open, closed and optional neutral values. Reject zero-span calibration. Map flexion with `(value-open)/(closed-open)` and clamp 0..1; map abduction around neutral with configured signed range. Preserve the untouched `GloveFrame` beside the mapped command when recording.

- [ ] **Step 5: Run tests and commit**

Run: `.\.venv\Scripts\python.exe -m pytest tests/official/test_glove.py -q`  
Expected: PASS.

```powershell
git add src/l20_official/glove.py tests/official/test_glove.py data/glove_sample.jsonl
git commit -m "feat: add safe UDP glove teleoperation input"
```

### Task 5: Add official tactile frames, simulation projection and replay

**Files:**
- Create: `src/l20_official/tactile.py`
- Create: `tests/official/test_tactile.py`
- Create: `data/tactile_sample.jsonl`

**Interfaces:**
- Produces: `TactileFrame`, `TactileSummary`, `parse_sdk_tactile_json()`, `SimulatedTactileSource.project()`, `TactileReplay`.

- [ ] **Step 1: Write matrix, orientation, palm and stale tests**

```python
def test_l20_sdk_matrix_requires_five_12_by_6_arrays():
    frame = parse_sdk_tactile_json(valid_five_finger_json(), hand="right", timestamp=1.0)
    assert frame.matrices["thumb"].shape == (12, 6)
    assert frame.palm_matrix is None
    assert frame.summary["thumb"].mass == pytest.approx(frame.matrices["thumb"].sum())

def test_peak_row_zero_remains_top_after_display_flip():
    matrix = np.zeros((12, 6)); matrix[0, 2] = 9
    display = display_matrix(matrix)
    assert np.unravel_index(np.argmax(display), display.shape) == (11, 2)

def test_missing_palm_is_unavailable_not_zero_pressure():
    frame = parse_sdk_tactile_json(valid_five_finger_json(), "left", 1.0)
    assert frame.palm_status is PalmStatus.UNAVAILABLE
```

- [ ] **Step 2: Run and verify missing module**

Run: `.\.venv\Scripts\python.exe -m pytest tests/official/test_tactile.py -q`  
Expected: FAIL during import.

- [ ] **Step 3: Implement immutable validated matrices**

```python
FINGERS = ("thumb", "index", "middle", "ring", "little")

def validate_matrix(value, *, shape=(12, 6)) -> np.ndarray:
    matrix = np.asarray(value, dtype=np.float32)
    if matrix.shape != shape or not np.isfinite(matrix).all():
        raise ValueError(f"L20 tactile matrix must be finite with shape {shape}")
    matrix.setflags(write=False)
    return matrix
```

- [ ] **Step 4: Implement simulated contact projection**

Define `ContactSample(finger, local_u, local_v, normal_force)`. Clamp normalized coordinates into columns 0..5 and rows 0..11, accumulate non-negative force, then apply a fixed 3×3 normalized Gaussian kernel. Label all generated frames `source="simulated"`; never convert them to grams.

- [ ] **Step 5: Run tests and commit**

Run: `.\.venv\Scripts\python.exe -m pytest tests/official/test_tactile.py -q`  
Expected: PASS.

```powershell
git add src/l20_official/tactile.py tests/official/test_tactile.py data/tactile_sample.jsonl
git commit -m "feat: add official L20 tactile data pipeline"
```

### Task 6: Build the GUI-independent dashboard state model

**Files:**
- Create: `src/l20_official/dashboard_model.py`
- Create: `tests/official/test_dashboard_model.py`

**Interfaces:**
- Produces: `DashboardState`, `DashboardReducer.apply_snapshot()`, `apply_event()`, `slider_event()`.

- [ ] **Step 1: Write state-reducer tests**

```python
def test_reserved_sliders_are_visible_but_disabled():
    state = DashboardState.initial("right")
    assert tuple(item.enabled for item in state.sliders[11:15]) == (False, False, False, False)

def test_tactile_stale_after_half_second():
    reducer = DashboardReducer(DashboardState.initial("right"))
    reducer.apply_tactile(tactile_frame(timestamp=1.0))
    assert reducer.tick(1.501).tactile_stale

def test_glove_diagnostics_expose_latency_and_drops():
    state = reduce_glove(sequence=8, received_at=2.0, source_timestamp=1.98, dropped=3)
    assert state.glove_latency_ms == pytest.approx(20.0)
    assert state.glove_dropped == 3
```

- [ ] **Step 2: Run and verify failure**

Run: `.\.venv\Scripts\python.exe -m pytest tests/official/test_dashboard_model.py -q`  
Expected: FAIL during import.

- [ ] **Step 3: Implement pure reducers**

Use frozen dataclasses and return a replaced state for each input. Store 20 slider descriptors with official Chinese labels and `enabled=False` for slots 11–14. Keep Qt types out of this module.

- [ ] **Step 4: Run tests and commit**

The reducer implementation is exact and Qt-free:

```python
@dataclass(frozen=True, slots=True)
class SliderState:
    slot: int
    label: str
    value: float
    enabled: bool

def apply_snapshot(self, snapshot: RuntimeSnapshot) -> DashboardState:
    sliders = tuple(replace(item, value=snapshot.command.values[item.slot])
                    for item in self.state.sliders)
    self.state = replace(self.state, sliders=sliders,
                         mapping_profile=snapshot.mapping_profile,
                         armed=snapshot.armed, hold=snapshot.hold,
                         estopped=snapshot.estopped)
    return self.state
```

Run: `.\.venv\Scripts\python.exe -m pytest tests/official/test_dashboard_model.py -q`  
Expected: PASS.

```powershell
git add src/l20_official/dashboard_model.py tests/official/test_dashboard_model.py
git commit -m "feat: add L20 control station state model"
```

### Task 7: Build the four-tab Qt control station

**Files:**
- Create: `src/l20_official/dashboard.py`
- Create: `tests/official/test_dashboard_qt.py`

**Interfaces:**
- Consumes: `DashboardState`, latest snapshot queue, reliable safety-event queue, latest control queue.
- Produces: `run_dashboard(config, queues) -> int`.

- [ ] **Step 1: Write Qt offscreen structure tests**

```python
@pytest.fixture(autouse=True)
def qt_offscreen(monkeypatch):
    monkeypatch.setenv("QT_QPA_PLATFORM", "offscreen")

def test_dashboard_has_four_tabs_and_twenty_sliders(qtbot):
    window = ControlStationWindow(test_queues(), DashboardState.initial("right"))
    qtbot.addWidget(window)
    assert [window.tabs.tabText(i) for i in range(window.tabs.count())] == [
        "关节控制", "触觉传感", "原始轨迹", "遥操作与诊断"
    ]
    assert len(window.joint_sliders) == 20
    assert all(not window.joint_sliders[i].isEnabled() for i in range(11, 15))

def test_dashboard_has_five_finger_heatmaps_and_unavailable_palm(qtbot):
    window = ControlStationWindow(test_queues(), DashboardState.initial("right"))
    assert set(window.tactile_images) == {"thumb", "index", "middle", "ring", "little"}
    assert "无掌心压感" in window.palm_status.text()
```

Use a lightweight local `qtbot` fixture built with `QApplication.instance()`; do not add pytest-qt.

- [ ] **Step 2: Run and verify failure**

Run: `.\.venv\Scripts\python.exe -m pytest tests/official/test_dashboard_qt.py -q`  
Expected: FAIL because dashboard module is missing.

- [ ] **Step 3: Implement the control and diagnostics tabs**

Create sliders from `DashboardState.sliders`; connect editable sliders to a 33 ms coalescing timer that sends one 20-value manual frame. Buttons send safety/mode events through the reliable queue. Add the persistent red `SIMULATION ONLY / HARDWARE OUTPUT DISABLED` banner.

```python
for item in state.sliders:
    slider = QtWidgets.QSlider(QtCore.Qt.Horizontal)
    slider.setRange(0, 255)
    slider.setValue(round(item.value))
    slider.setEnabled(item.enabled)
    slider.valueChanged.connect(self._schedule_manual_frame)
    self.joint_sliders.append(slider)
self.control_timer = QtCore.QTimer(self)
self.control_timer.setSingleShot(True)
self.control_timer.setInterval(33)
self.control_timer.timeout.connect(self._publish_manual_frame)
```

- [ ] **Step 4: Implement trajectory and tactile tabs**

Use four grouped raw20 plots with point-line curves and cursor. Use five `ImageItem` heatmaps, five 100-value waveform curves and a disabled palm panel. Apply `np.flipud(matrix)` for display and show raw max/mass separately.

```python
def _update_tactile(self, frame: TactileFrame) -> None:
    for finger in FINGERS:
        matrix = frame.matrices[finger]
        self.tactile_images[finger].setImage(np.flipud(matrix), autoLevels=False)
        history = self.tactile_history[finger]
        history.append(float(matrix.sum()))
        self.tactile_curves[finger].setData(tuple(history))
```

- [ ] **Step 5: Run tests and commit**

Run: `.\.venv\Scripts\python.exe -m pytest tests/official/test_dashboard_qt.py tests/official/test_dashboard_model.py -q`  
Expected: PASS without showing a desktop window.

```powershell
git add src/l20_official/dashboard.py tests/official/test_dashboard_qt.py
git commit -m "feat: add official L20 control and tactile GUI"
```

### Task 8: Orchestrate MuJoCo, GUI, glove and simulated tactile

**Files:**
- Create: `src/l20_official/runtime.py`
- Create: `tests/official/test_runtime.py`

**Interfaces:**
- Produces: `RuntimeConfig`, `OfficialRuntime.run(max_frames=None)`, `RuntimeResult`.

- [ ] **Step 1: Write headless runtime and process-lifecycle tests**

```python
def test_headless_manual_runtime_drives_sdk_urdf_mapping():
    runtime = OfficialRuntime(RuntimeConfig(hand="right", gui=False, input="manual", tactile="simulated"))
    result = runtime.run(max_frames=500)
    assert result.frames == 500
    assert result.mapping_profile == "sdk_urdf"
    assert result.hardware_output_enabled is False

def test_runtime_reaps_dashboard_process(monkeypatch):
    runtime = OfficialRuntime(RuntimeConfig(hand="right", gui=True), dashboard_target=short_dashboard)
    result = runtime.run(max_frames=20)
    assert result.dashboard_exitcode == 0
    assert not result.dashboard_alive
```

Add UDP glove integration: start runtime headless in glove mode, send three increasing frames to localhost, assert the latest mapped command reaches the backend, then advance fake time beyond 150 ms and assert hold/disarm.

- [ ] **Step 2: Run and verify failure**

Run: `.\.venv\Scripts\python.exe -m pytest tests/official/test_runtime.py -q`  
Expected: FAIL during import.

- [ ] **Step 3: Implement simulation orchestration**

Compose `OfficialL20Mapper`, `MujocoBackend`, `ControlArbiter`, selected glove/control source and tactile provider. Maintain three channels: snapshot latest queue, continuous control latest queue and reliable event queue. Convert accepted q16 through URDF mimic before every backend command.

```python
while max_frames is None or frames < max_frames:
    self._drain_reliable_events()
    self._drain_latest_control()
    self._poll_selected_source()
    decision = self.arbiter.tick(self.clock())
    if decision.emit:
        self.backend.set_target(self.mapper.to_q21(decision.command))
    self.backend.step()
    self._publish_latest_snapshot(self._snapshot(decision))
    frames += 1
```

- [ ] **Step 4: Implement MuJoCo contact extraction**

For each contact, resolve geom → body → distal finger name. Use the body arrays directly: `local = data.xmat[body_id].reshape(3, 3).T @ (contact.pos - data.xpos[body_id])`. Normalize two preselected local axes against bounds cached from the distal mesh vertices, then create `ContactSample`. Ignore floor/base and non-fingertip contacts.

- [ ] **Step 5: Run stability and lifecycle tests**

Run: `.\.venv\Scripts\python.exe -m pytest tests/official/test_runtime.py tests/test_mujoco_backend.py -q`  
Expected: PASS with no orphan dashboard process.

- [ ] **Step 6: Commit**

```powershell
git add src/l20_official/runtime.py tests/official/test_runtime.py
git commit -m "feat: orchestrate official L20 teleop simulation"
```

### Task 9: Add optional ROS2 and explicit vision boundaries

**Files:**
- Create: `src/l20_official/ros2_bridge.py`
- Create: `src/l20_official/vision.py`
- Create: `tests/official/test_optional_bridges.py`

**Interfaces:**
- Produces: `ros2_available()`, `Ros2TopicConfig`, `Ros2InputBridge`, `VisionSource`, `UnconfiguredVisionSource`.

- [ ] **Step 1: Write no-ROS and no-vision tests**

```python
def test_ros2_unavailable_does_not_break_default_import(monkeypatch):
    monkeypatch.setitem(sys.modules, "rclpy", None)
    assert not ros2_available()
    with pytest.raises(RuntimeError, match="rclpy"):
        Ros2InputBridge(Ros2TopicConfig.for_hand("right"))

def test_unconfigured_vision_is_explicit():
    frame = UnconfiguredVisionSource().latest()
    assert frame.available is False
    assert "官方 SDK 未提供" in frame.status
```

- [ ] **Step 2: Run and verify failure**

Run: `.\.venv\Scripts\python.exe -m pytest tests/official/test_optional_bridges.py -q`  
Expected: FAIL during import.

- [ ] **Step 3: Implement delayed ROS2 imports and Topic config**

Do not import `rclpy` at module import time. Inside `start()`, import `rclpy`, `sensor_msgs.msg.JointState` and `std_msgs.msg.String`; subscribe to raw/arc/glove/matrix/mass Topics from the manifest. Convert callbacks into typed frames and push them to latest-value queues. Publish only `/cb_{hand}_hand_state_sim`; do not create a hardware command publisher.

```python
def start(self) -> None:
    try:
        import rclpy
        from sensor_msgs.msg import JointState
        from std_msgs.msg import String
    except ImportError as exc:
        raise RuntimeError("ROS2 bridge requires rclpy, sensor_msgs and std_msgs") from exc
    rclpy.init(args=None)
    self.node = rclpy.create_node("l20_official_sim_bridge")
    self.node.create_subscription(JointState, self.config.raw_command,
                                  self._on_raw_command, 10)
    self.node.create_subscription(String, self.config.matrix,
                                  self._on_matrix, 10)
    self.state_publisher = self.node.create_publisher(
        JointState, self.config.simulated_state, 10)
```

- [ ] **Step 4: Implement the vision contract and commit**

```python
class VisionSource(Protocol):
    def latest(self) -> VisionFrame: ...

@dataclass(frozen=True, slots=True)
class VisionFrame:
    timestamp: float | None
    available: bool
    status: str
    image_rgb: np.ndarray | None
```

Run: `.\.venv\Scripts\python.exe -m pytest tests/official/test_optional_bridges.py -q`  
Expected: PASS.

```powershell
git add src/l20_official/ros2_bridge.py src/l20_official/vision.py tests/official/test_optional_bridges.py
git commit -m "feat: add optional official ROS2 and vision boundaries"
```

### Task 10: Add CLI, documentation and end-to-end verification

**Files:**
- Create: `src/l20_official/cli.py`
- Create: `tests/official/test_cli.py`
- Modify: `README.md`
- Create: `docs/official-l20-teleop-usage.md`
- Modify: `docs/verification.md`
- Modify: `scripts/setup_windows.ps1`

**Interfaces:**
- Produces: `l20-official validate`, `gui`, `glove-listen`, `glove-replay`, `tactile-replay`.

- [ ] **Step 1: Write parser and finite smoke tests**

```python
def test_gui_defaults_to_manual_and_simulated_tactile():
    args = parser().parse_args(["gui", "--hand", "right", "--frames", "5"])
    assert args.input == "manual"
    assert args.tactile == "simulated"

def test_validate_reports_upstream_thumb_conflict(capsys):
    assert main(["validate", "--hand", "both"]) == 0
    output = capsys.readouterr().out
    assert "sdk_urdf" in output
    assert "thumb slots 5/10" in output

def test_hardware_output_flag_does_not_exist():
    with pytest.raises(SystemExit):
        parser().parse_args(["gui", "--enable-hardware"])
```

- [ ] **Step 2: Run and verify missing CLI**

Run: `.\.venv\Scripts\python.exe -m pytest tests/official/test_cli.py -q`  
Expected: FAIL during import.

- [ ] **Step 3: Implement CLI dispatch**

Map CLI arguments into `RuntimeConfig`. `gui --frames 0` runs until window close; positive frames enable deterministic GUI smoke. `glove-listen` prints validated frame metadata without running hardware. Errors return 1 with a concise message.

```python
def parser() -> argparse.ArgumentParser:
    root = argparse.ArgumentParser(prog="l20-official")
    commands = root.add_subparsers(dest="command", required=True)
    validate = commands.add_parser("validate")
    validate.add_argument("--hand", choices=("left", "right", "both"), default="both")
    gui = commands.add_parser("gui")
    gui.add_argument("--hand", choices=("left", "right"), default="right")
    gui.add_argument("--input", choices=("manual", "glove", "replay", "ros2"), default="manual")
    gui.add_argument("--tactile", choices=("simulated", "replay", "ros2"), default="simulated")
    gui.add_argument("--frames", type=non_negative_int, default=0)
    return root

def main(argv: Sequence[str] | None = None) -> int:
    args = parser().parse_args(argv)
    return dispatch(args)
```

- [ ] **Step 4: Run the complete automated suite**

Run: `.\.venv\Scripts\python.exe -m pytest -q`  
Expected: all original and official tests pass.

- [ ] **Step 5: Run official validation and headless teleop checks**

```powershell
.\.venv\Scripts\python.exe -m l20_official validate --hand both
.\.venv\Scripts\python.exe -m l20_official glove-replay data\glove_sample.jsonl --hand left --frames 2500
.\.venv\Scripts\python.exe -m l20_official glove-replay data\glove_sample.jsonl --hand right --frames 2500
```

Expected: both hands load the official assets, print the mapping conflict/profile, replay deterministically, settle below the dynamics thresholds and never enable hardware output.

- [ ] **Step 6: Run GUI and sensor visual verification**

```powershell
.\.venv\Scripts\python.exe -m l20_official gui --hand right --input manual --tactile simulated --frames 600
.\.venv\Scripts\python.exe -m l20_official gui --hand left --input replay --tactile replay --frames 600
```

Expected: MuJoCo viewer and four-tab dashboard open; sliders, trajectory, five heatmaps and diagnostics update; palm reports unavailable; both commands exit zero with no orphan process.

- [ ] **Step 7: Update concise Chinese usage and verification evidence**

Document install, validation, GUI, UDP schema, sample sender, calibration, replay, ROS2 optional Topics, palm/tactile limitations and hardware-disabled boundary. Record exact test count, versions, commands, exit codes, latency, watchdog result and dynamics maxima in `docs/verification.md`.

- [ ] **Step 8: Commit and final clean-tree verification**

```powershell
git add pyproject.toml src/l20_official tests/official README.md docs scripts/setup_windows.ps1 config data
git commit -m "docs: deliver verified official L20 teleop platform"
git status --short
.\.venv\Scripts\python.exe -m pytest -q
.\.venv\Scripts\python.exe -m l20_official validate --hand both
```

Expected: clean working tree, full suite passes, both hands validate, and the official branch contains no hardware-output option.
