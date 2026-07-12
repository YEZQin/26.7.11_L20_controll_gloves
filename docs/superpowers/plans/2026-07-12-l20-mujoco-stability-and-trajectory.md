# L20 MuJoCo Stability and Trajectory Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Replace the default PyBullet simulation with the official LinkerHand L20 MuJoCo model, correct the official 20-slot mapping, remove the diagnosed oscillation, and add a synchronized point-line raw trajectory window.

**Architecture:** Keep `command20 -> q16 -> q21` as the hardware-compatible boundary, but make the mapping table match official `L20_JOINT_MAP`. Validate the official URDF against its paired MJCF before `MujocoBackend` controls named position actuators. Run pyqtgraph in a separate process and send it non-blocking snapshots so GUI rendering cannot delay physics.

**Tech Stack:** Python 3.10–3.12, MuJoCo 3.10.0, PyQt5 5.15.11, pyqtgraph 0.14.0, PyBullet 3.2.7 compatibility backend, pytest 8.4.1.

## Global Constraints

- Default backend is `mujoco`; `pybullet` remains available only through an explicit CLI option.
- Runtime model assets are pinned to `linker-bot/linkerhand-sim` commit `539f03b2a96bd1456db0b5ff2abeee14326207d2`.
- Protocol and preset assets are pinned to `linker-bot/linkerhand-ros2-sdk` commit `5f4f36c660843f7fc26990348d49b402ed9fac48`.
- Hardware, CAN, RS485 and ROS2 output remain disabled.
- `smoke` must stay headless and must never start the trajectory process.
- The raw plot always displays untouched SDK values in the range 0–255.
- Stability acceptance is finite state, no joint-limit violation, settled maximum velocity `< 0.1 rad/s`, and settled q16 RMS error `< 0.02 rad`.

---

## File Structure

- `src/l20_sim/mjcf.py`: parse and cross-validate official MJCF against the validated URDF.
- `src/l20_sim/backend.py`: retain shared backend types and PyBullet compatibility backend.
- `src/l20_sim/mujoco_backend.py`: own MuJoCo loading, named actuator control, state reads and viewer lifecycle.
- `src/l20_sim/trajectory_view.py`: own plot payloads, curve grouping and the isolated Qt process.
- `src/l20_sim/app.py`: publish frame snapshots and calculate backend-independent tracking diagnostics.
- `src/l20_sim/cli.py`: select backend, enable the plot window, and route validation.
- `src/l20_sim/mapping.py` and `src/l20_sim/protocol.py`: encode the official 20-slot-to-joint mapping.
- `assets/l20/{left,right}/*.xml`: vendored official MuJoCo models beside the existing URDF and meshes.
- `tests/test_mjcf.py`, `tests/test_mujoco_backend.py`, `tests/test_trajectory_view.py`: focused new coverage.

### Task 1: Vendor and validate the official MuJoCo assets

**Files:**
- Create: `assets/l20/left/linkerhand_l20_left.xml`
- Create: `assets/l20/right/linkerhand_l20_right.xml`
- Create: `src/l20_sim/mjcf.py`
- Modify: `src/l20_sim/paths.py`
- Modify: `src/l20_sim/model.py`
- Modify: `pyproject.toml`
- Modify: `assets/UPSTREAM.md`
- Test: `tests/test_mjcf.py`
- Test: `tests/test_paths.py`

**Interfaces:**
- Consumes: `UrdfModel`, `JointSpec`, `urdf_path(hand)`.
- Produces: `mjcf_path(hand: str) -> Path`, `MjcfModel`, and `validate_l20_mjcf(path: Path, urdf: UrdfModel) -> MjcfModel`.

- [ ] **Step 1: Write failing path and model-validation tests**

```python
@pytest.mark.parametrize("hand", ["left", "right"])
def test_official_mjcf_matches_urdf(hand):
    urdf = validate_l20_model(urdf_path(hand))
    mjcf = validate_l20_mjcf(mjcf_path(hand), urdf)
    assert set(mjcf.joints) == set(urdf.revolute)
    assert set(mjcf.actuator_joints) == set(urdf.revolute)
    assert len(mjcf.actuator_joints) == 21
    assert mjcf.mesh_count == 27

def test_mjcf_path_rejects_unknown_hand():
    with pytest.raises(ValueError, match="left or right"):
        mjcf_path("centre")
```

- [ ] **Step 2: Run tests and confirm the missing API failure**

Run: `.\.venv\Scripts\python.exe -m pytest tests/test_mjcf.py tests/test_paths.py -q`  
Expected: FAIL because `mjcf_path` and `validate_l20_mjcf` do not exist.

- [ ] **Step 3: Copy the exact official XML files and record hashes**

Run:

```powershell
Copy-Item .upstream\linkerhand-sim\linker_hand_mujoco_ros2\linker_hand_mujoco_ros2\urdf\L20\linker_hand_l20_left\linker_hand_l20_left.xml assets\l20\left\linkerhand_l20_left.xml
Copy-Item .upstream\linkerhand-sim\linker_hand_mujoco_ros2\linker_hand_mujoco_ros2\urdf\L20\linker_hand_l20_right\linker_hand_l20_right.xml assets\l20\right\linkerhand_l20_right.xml
Get-FileHash assets\l20\left\linkerhand_l20_left.xml -Algorithm SHA256
Get-FileHash assets\l20\right\linkerhand_l20_right.xml -Algorithm SHA256
```

Expected: both files exist and hashes are copied verbatim into `EXPECTED_MJCF_SHA256`.

- [ ] **Step 4: Implement MJCF inspection and URDF cross-validation**

```python
@dataclass(frozen=True, slots=True)
class MjcfModel:
    path: Path
    model_name: str
    joints: dict[str, tuple[float, float]]
    actuator_joints: tuple[str, ...]
    mesh_count: int

def validate_l20_mjcf(path: Path, urdf: UrdfModel) -> MjcfModel:
    model = inspect_mjcf(path)
    errors = []
    if set(model.joints) != set(urdf.revolute):
        errors.append("MJCF revolute names differ from URDF")
    if set(model.actuator_joints) != set(urdf.revolute):
        errors.append("MJCF actuator joints differ from URDF")
    for name, (lower, upper) in model.joints.items():
        source = urdf.revolute[name]
        if not math.isclose(lower, source.lower, abs_tol=1e-6) or not math.isclose(upper, source.upper, abs_tol=1e-6):
            errors.append(f"joint limit mismatch for {name}")
    if model.mesh_count != 27:
        errors.append(f"expected 27 MJCF meshes, found {model.mesh_count}")
    if errors:
        raise ModelValidationError("; ".join(errors))
    return model
```

Add `mjcf_path()` beside `urdf_path()`, add both XML files to setuptools data files, and document the exact upstream paths and hashes in `assets/UPSTREAM.md`.

- [ ] **Step 5: Run focused tests**

Run: `.\.venv\Scripts\python.exe -m pytest tests/test_mjcf.py tests/test_paths.py tests/test_model.py -q`  
Expected: PASS.

- [ ] **Step 6: Commit the validated assets**

```powershell
git add assets pyproject.toml src/l20_sim/mjcf.py src/l20_sim/paths.py src/l20_sim/model.py tests/test_mjcf.py tests/test_paths.py
git commit -m "feat: add validated official L20 MuJoCo models"
```

### Task 2: Correct the official L20 protocol mapping

**Files:**
- Modify: `src/l20_sim/protocol.py`
- Modify: `src/l20_sim/mapping.py`
- Modify: `config/l20_mapping.json`
- Modify: `tests/test_mapping.py`
- Modify: `tests/test_protocol.py`

**Interfaces:**
- Consumes: official source-slot map `{joint_name: slot_index}` and validated URDF limits.
- Produces: `L20_JOINT_TO_SLOT`, corrected `L20_Q16_NAMES`, `L20Mapper.to_q16()`, `to_command20()` and `expand_mimics()`.

- [ ] **Step 1: Write official golden mapping tests**

```python
OFFICIAL = {
    "thumb_joint0": 10, "thumb_joint1": 5, "thumb_joint2": 0, "thumb_joint3": 15,
    "index_joint0": 6, "index_joint1": 1, "index_joint2": 16,
    "middle_joint0": 7, "middle_joint1": 2, "middle_joint2": 17,
    "ring_joint0": 8, "ring_joint1": 3, "ring_joint2": 18,
    "little_joint0": 9, "little_joint1": 4, "little_joint2": 19,
}

def test_q16_uses_official_l20_joint_map():
    command = L20Command20.from_values(range(20))
    q16 = mapper("right").to_q16(command)
    for name, slot in OFFICIAL.items():
        assert q16[name] == pytest.approx(expected_angle("right", name, slot))

def test_mimics_follow_urdf_ratios():
    q21 = mapper("right").expand_mimics(mapper("right").to_q16(open_command()))
    assert q21["thumb_joint4"] == pytest.approx(q21["thumb_joint3"])
    assert q21["index_joint3"] == pytest.approx(q21["index_joint2"] * 1.06399)
```

- [ ] **Step 2: Run the golden test and confirm the current slot-order failure**

Run: `.\.venv\Scripts\python.exe -m pytest tests/test_mapping.py -q`  
Expected: FAIL showing `thumb_joint0` was read from slot 0 instead of slot 10.

- [ ] **Step 3: Replace positional zip mapping with a named official table**

```python
L20_JOINT_TO_SLOT = {
    "thumb_joint0": 10, "thumb_joint1": 5, "thumb_joint2": 0, "thumb_joint3": 15,
    "index_joint0": 6, "index_joint1": 1, "index_joint2": 16,
    "middle_joint0": 7, "middle_joint1": 2, "middle_joint2": 17,
    "ring_joint0": 8, "ring_joint1": 3, "ring_joint2": 18,
    "little_joint0": 9, "little_joint1": 4, "little_joint2": 19,
}

for name, slot in L20_JOINT_TO_SLOT.items():
    joint = self.model.independent_revolute[name]
    ratio = command.values[slot] / 255.0
    if self.directions[slot] < 0:
        ratio = 1.0 - ratio
    targets[name] = joint.lower + ratio * (joint.upper - joint.lower)
```

Make `to_command20()` use the inverse table and assert at import/test time that the table covers exactly the 16 active slots and exactly the 16 independent joints.

- [ ] **Step 4: Run mapping, source and trajectory regression tests**

Run: `.\.venv\Scripts\python.exe -m pytest tests/test_protocol.py tests/test_mapping.py tests/test_sources.py tests/test_trajectory.py -q`  
Expected: PASS.

- [ ] **Step 5: Commit the protocol correction**

```powershell
git add config/l20_mapping.json src/l20_sim/protocol.py src/l20_sim/mapping.py tests/test_mapping.py tests/test_protocol.py
git commit -m "fix: align L20 slots with official joint map"
```

### Task 3: Implement the named MuJoCo backend with stability checks

**Files:**
- Create: `src/l20_sim/mujoco_backend.py`
- Modify: `src/l20_sim/backend.py`
- Modify: `pyproject.toml`
- Test: `tests/test_mujoco_backend.py`

**Interfaces:**
- Consumes: `mjcf_path(hand)`, `validate_l20_model()`, `validate_l20_mjcf()`, and a complete `dict[str, float]` q21 target.
- Produces: `MujocoBackend(hand: str, gui: bool = False)`, `BackendState`, and `StabilityMetrics`.

- [ ] **Step 1: Add pinned dependencies and install the editable project**

Set project dependencies to:

```toml
dependencies = [
  "mujoco==3.10.0",
  "PyQt5==5.15.11",
  "pyqtgraph==0.14.0",
  "pybullet==3.2.7",
]
```

Run: `.\.venv\Scripts\python.exe -m pip install -e ".[dev]"`  
Expected: installation succeeds and `python -c "import mujoco; print(mujoco.__version__)"` prints `3.10.0`.

- [ ] **Step 2: Write backend load, command, hold and stability tests**

```python
@pytest.mark.parametrize("hand", ["left", "right"])
def test_mujoco_backend_loads_all_named_actuators(hand):
    backend = MujocoBackend(hand)
    backend.load()
    try:
        assert set(backend.actuator_by_joint) == set(backend.model_spec.revolute)
        assert len(backend.actuator_by_joint) == 21
    finally:
        backend.shutdown()

@pytest.mark.parametrize("hand", ["left", "right"])
def test_open_pose_settles_without_oscillation(hand):
    backend, q21 = backend_and_pose(hand, "张开")
    backend.load()
    try:
        for _ in range(2000):
            backend.command(q21)
            backend.step()
        state = backend.get_state()
        assert max(abs(v) for v in state.velocities.values()) < 0.1
        assert rms(q21[n] - state.positions[n] for n in independent_names()) < 0.02
    finally:
        backend.shutdown()
```

Also assert missing/non-finite targets are rejected, `hold()` zeros qvel and captures qpos, and every measured qpos stays within the URDF/MJCF limit intersection.

Add a viewer-key test that calls the backend key callback with Space, `.`, `L`, `+`, `-`, `E` and `Q` key codes and asserts `poll_keys()` returns the existing application key names. Assert a closed viewer produces `{"q"}` so closing the model window ends the run.

- [ ] **Step 3: Run the focused tests and confirm the missing backend failure**

Run: `.\.venv\Scripts\python.exe -m pytest tests/test_mujoco_backend.py -q`  
Expected: FAIL because `MujocoBackend` does not exist.

- [ ] **Step 4: Implement backend loading and named actuator control**

```python
class MujocoBackend:
    def load(self) -> None:
        import mujoco
        self.model_spec = validate_l20_model(urdf_path(self.hand))
        validate_l20_mjcf(mjcf_path(self.hand), self.model_spec)
        self.model = mujoco.MjModel.from_xml_path(str(mjcf_path(self.hand)))
        self.model.dof_damping[:] = 0.8
        self.data = mujoco.MjData(self.model)
        self.joint_ids = {name: mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_JOINT, name) for name in self.model_spec.revolute}
        self.actuator_by_joint = actuator_joint_map(self.model)
        mujoco.mj_forward(self.model, self.data)

    def command(self, q21: dict[str, float]) -> None:
        validate_complete_finite_targets(q21, self.model_spec.revolute)
        for name, actuator_id in self.actuator_by_joint.items():
            lower, upper = self.control_limits[name]
            self.data.ctrl[actuator_id] = min(upper, max(lower, q21[name]))
        self._target = dict(q21)
```

Use each joint's `jnt_qposadr` and `jnt_dofadr` for state reads. Build contacts using `data.contact[index].geom1`, `geom2`, `dist` and `mj_contactForce`. Create the passive viewer only when `gui=True`.

Create the passive viewer with a backend-owned `key_callback`, translate its key codes into the existing application key names, and drain them from a thread-safe queue in `poll_keys()`. `step()` calls `viewer.sync()` after `mj_step()`; `poll_keys()` emits `q` once when `viewer.is_running()` becomes false.

- [ ] **Step 5: Run backend tests and tune only from measured evidence**

Run: `.\.venv\Scripts\python.exe -m pytest tests/test_mujoco_backend.py -q`  
Expected: PASS with both hands below the stated velocity and RMS thresholds. If a threshold fails, print the measured joint, qpos, qvel and target before changing damping or timestep.

- [ ] **Step 6: Commit the MuJoCo backend**

```powershell
git add pyproject.toml src/l20_sim/backend.py src/l20_sim/mujoco_backend.py tests/test_mujoco_backend.py
git commit -m "feat: add stable named MuJoCo backend"
```

### Task 4: Extend application diagnostics and structured logging

**Files:**
- Modify: `src/l20_sim/backend.py`
- Modify: `src/l20_sim/app.py`
- Modify: `src/l20_sim/recorder.py`
- Modify: `tests/test_app.py`
- Modify: `tests/test_recorder.py`

**Interfaces:**
- Consumes: q21 targets and `BackendState.positions/velocities/contacts`.
- Produces: `FrameSnapshot`, extended `FrameRecord`, `tracking_rms_error`, `max_abs_velocity`, and `settled`.

- [ ] **Step 1: Write failing diagnostic-record tests**

```python
def test_frame_record_contains_backend_targets_and_stability(tmp_path):
    backend = CountingBackend()
    app = make_app(backend, recorder=FrameRecorder(tmp_path / "frames.jsonl"))
    app.run(max_frames=2)
    row = json.loads((tmp_path / "frames.jsonl").read_text(encoding="utf-8").splitlines()[-1])
    assert row["backend"] == "counting"
    assert set(row["q21_target"]) == set(app.mapper.model.revolute)
    assert isinstance(row["max_abs_velocity"], float)
    assert isinstance(row["tracking_rms_error"], float)
    assert isinstance(row["settled"], bool)
```

- [ ] **Step 2: Run tests and confirm missing fields**

Run: `.\.venv\Scripts\python.exe -m pytest tests/test_app.py tests/test_recorder.py -q`  
Expected: FAIL on missing diagnostic fields.

- [ ] **Step 3: Add immutable frame snapshots and finite metric calculations**

```python
@dataclass(frozen=True, slots=True)
class FrameSnapshot:
    playback_time: float
    command20: tuple[float, ...]
    q16_target: dict[str, float]
    q21_target: dict[str, float]
    state: BackendState

def rms_error(target, actual, names):
    errors = [target[name] - actual[name] for name in names]
    return math.sqrt(sum(value * value for value in errors) / len(errors))
```

Store the latest q21 target before `backend.command()`. Mark a frame settled only when RMS error `< 0.02` and maximum absolute qvel `< 0.1`; the long-window stability assertion remains in backend/integration tests rather than changing this per-frame definition.

- [ ] **Step 4: Run tests and commit**

Run: `.\.venv\Scripts\python.exe -m pytest tests/test_app.py tests/test_recorder.py -q`  
Expected: PASS.

```powershell
git add src/l20_sim/backend.py src/l20_sim/app.py src/l20_sim/recorder.py tests/test_app.py tests/test_recorder.py
git commit -m "feat: record L20 tracking stability metrics"
```

### Task 5: Build the non-blocking raw trajectory window

**Files:**
- Create: `src/l20_sim/trajectory_view.py`
- Create: `tests/test_trajectory_view.py`
- Modify: `src/l20_sim/app.py`
- Modify: `tests/test_app.py`

**Interfaces:**
- Consumes: full `MotionSample` sequences and live `FrameSnapshot` values.
- Produces: `TrajectorySeries`, `PlotUpdate`, and `TrajectoryMonitor.start()/publish()/close()`.

- [ ] **Step 1: Write plot grouping and queue-overflow tests**

```python
def test_raw_series_are_grouped_by_sdk_semantics(csv_source):
    series = build_trajectory_series(csv_source.samples)
    assert series.groups == ((0,1,2,3,4), (5,6,7,8,9), (10,11,12,13,14), (15,16,17,18,19))
    assert series.values[0][0] == csv_source.samples[0].command.values[0]
    assert series.values[19][-1] == csv_source.samples[-1].command.values[19]

def test_publish_replaces_stale_update_without_blocking():
    queue = FakeFullQueue()
    publish_latest(queue, PlotUpdate(1.0, command(), {}, {}))
    assert queue.get_nowait().playback_time == 1.0
```

- [ ] **Step 2: Run tests and confirm the missing monitor failure**

Run: `.\.venv\Scripts\python.exe -m pytest tests/test_trajectory_view.py -q`  
Expected: FAIL because the trajectory view module does not exist.

- [ ] **Step 3: Implement serializable plot data and latest-only publishing**

```python
PLOT_GROUPS = ((0,1,2,3,4), (5,6,7,8,9), (10,11,12,13,14), (15,16,17,18,19))

def publish_latest(queue, update):
    try:
        queue.put_nowait(update)
    except Full:
        try:
            queue.get_nowait()
        except Empty:
            pass
        queue.put_nowait(update)
```

`TrajectoryMonitor` must create its `multiprocessing` context with `spawn`, use `Queue(maxsize=1)`, and join with a finite timeout. If the child remains alive after the normal close signal, call `terminate()` and then `join()`.

- [ ] **Step 4: Implement the child Qt window**

Create four pyqtgraph plots with raw point-line curves (`symbol="o"`, `symbolSize=4`) and a shared time cursor. Slots 11–14 use gray pens. The child polls the queue with a `QTimer` at 30 Hz, updates only the cursor/live overlays, and never edits the preloaded raw arrays.

- [ ] **Step 5: Connect snapshots without coupling the app to Qt**

Add an optional `frame_sink: Callable[[FrameSnapshot], None] | None` to `SimulationApp`; call it after `get_state()` and before recording. The app knows nothing about processes, PyQt5 or pyqtgraph.

- [ ] **Step 6: Run tests and commit**

Run: `.\.venv\Scripts\python.exe -m pytest tests/test_trajectory_view.py tests/test_app.py -q`  
Expected: PASS.

```powershell
git add src/l20_sim/trajectory_view.py src/l20_sim/app.py tests/test_trajectory_view.py tests/test_app.py
git commit -m "feat: add synchronized raw trajectory window"
```

### Task 6: Make MuJoCo and the trajectory window the CLI defaults

**Files:**
- Modify: `src/l20_sim/cli.py`
- Modify: `tests/test_cli.py`
- Modify: `src/l20_sim/sources.py`
- Modify: `tests/test_sources.py`

**Interfaces:**
- Consumes: `MujocoBackend`, `PyBulletBackend`, `TrajectoryMonitor`, and source samples.
- Produces: `--backend {mujoco,pybullet}`, `--no-trajectory-window`, MuJoCo-default `run/smoke`, and expanded `validate` output.

- [ ] **Step 1: Write parser and backend-selection tests**

```python
def test_mujoco_is_default_backend():
    assert _parser().parse_args(["smoke"]).backend == "mujoco"

def test_run_trajectory_window_can_be_disabled():
    args = _parser().parse_args(["run", "--no-trajectory-window"])
    assert args.trajectory_window is False

def test_smoke_has_no_trajectory_window():
    args = _parser().parse_args(["smoke"])
    assert args.trajectory_window is False
```

- [ ] **Step 2: Run tests and confirm missing arguments**

Run: `.\.venv\Scripts\python.exe -m pytest tests/test_cli.py -q`  
Expected: FAIL because the parser has no backend or trajectory flags.

- [ ] **Step 3: Add backend factory and monitor lifecycle**

```python
def _make_backend(name: str, hand: str, gui: bool) -> HandBackend:
    if name == "mujoco":
        return MujocoBackend(hand, gui=gui)
    if name == "pybullet":
        return PyBulletBackend(hand, gui=gui)
    raise ValueError(f"unknown backend: {name}")
```

For CSV, pass all `CsvSource.samples` to the monitor. For a preset, pass a one-element tuple. Start the monitor before `app.run()`, assign `monitor.publish` as the frame sink, and close it in a `finally` block. Print `MuJoCo GUI OK` or `MuJoCo DIRECT smoke OK` using the selected backend name.

- [ ] **Step 4: Extend validation and run focused tests**

Make `_validate()` call both `validate_l20_model()` and `validate_l20_mjcf()` and print `21 MuJoCo actuators`.

Run: `.\.venv\Scripts\python.exe -m pytest tests/test_cli.py tests/test_sources.py -q`  
Expected: PASS.

- [ ] **Step 5: Commit CLI integration**

```powershell
git add src/l20_sim/cli.py src/l20_sim/sources.py tests/test_cli.py tests/test_sources.py
git commit -m "feat: default L20 CLI to MuJoCo dual-window mode"
```

### Task 7: Remove the PyBullet self-collision regression

**Files:**
- Modify: `src/l20_sim/backend.py`
- Modify: `tests/test_backend.py`

**Interfaces:**
- Consumes: existing `PyBulletBackend` public API.
- Produces: a compatibility backend that does not activate destructive full self-collision.

- [ ] **Step 1: Write a regression test matching the diagnosed failure**

```python
def test_pybullet_open_pose_has_no_internal_collision_explosion():
    backend, q21 = backend_and_pose("right", "张开")
    backend.load()
    try:
        for _ in range(600):
            backend.command(q21)
            backend.step()
        state = backend.get_state()
        assert state.collision_count == 0
        assert max(abs(v) for v in state.velocities.values()) < 0.1
        assert max(abs(q21[n] - state.positions[n]) for n in q21) < 0.02
    finally:
        backend.shutdown()
```

- [ ] **Step 2: Run the regression and observe the existing failure**

Run: `.\.venv\Scripts\python.exe -m pytest tests/test_backend.py::test_pybullet_open_pose_has_no_internal_collision_explosion -q`  
Expected: FAIL with nonzero internal contacts and large velocity/error.

- [ ] **Step 3: Stop enabling full self-collision**

Replace:

```python
flags = p.URDF_USE_INERTIA_FROM_FILE | p.URDF_USE_SELF_COLLISION
```

with:

```python
flags = p.URDF_USE_INERTIA_FROM_FILE
```

Do not change controller gains unless the no-self-collision regression still produces measured instability.

- [ ] **Step 4: Run and commit the regression fix**

Run: `.\.venv\Scripts\python.exe -m pytest tests/test_backend.py -q`  
Expected: PASS.

```powershell
git add src/l20_sim/backend.py tests/test_backend.py
git commit -m "fix: prevent L20 PyBullet self-collision explosion"
```

### Task 8: Documentation, full verification and GUI handoff

**Files:**
- Modify: `README.md`
- Modify: `docs/verification.md`
- Modify: `scripts/setup_windows.ps1`
- Test: all `tests/`

**Interfaces:**
- Consumes: final CLI and pinned dependencies.
- Produces: concise Chinese usage instructions and reproducible verification evidence.

- [ ] **Step 1: Update setup and concise usage instructions**

Document these exact commands:

```powershell
.\.venv\Scripts\python.exe -m pip install -e ".[dev]"
.\.venv\Scripts\python.exe -m l20_sim validate --hand both
.\.venv\Scripts\python.exe -m l20_sim smoke --hand left --frames 2000
.\.venv\Scripts\python.exe -m l20_sim smoke --hand right --frames 2000
.\.venv\Scripts\python.exe -m l20_sim run --hand right --csv data\sample_open_fist.csv --loop
```

Explain that `run` opens MuJoCo plus the point-line trajectory window, `--no-trajectory-window` disables the plot, and `--backend pybullet` selects compatibility mode. Keep the hardware-disabled warning visible.

- [ ] **Step 2: Run the complete automated suite**

Run: `.\.venv\Scripts\python.exe -m pytest -q`  
Expected: every test passes with no warnings caused by this project.

- [ ] **Step 3: Run model and headless cross-validation**

Run:

```powershell
.\.venv\Scripts\python.exe -m l20_sim validate --hand both
.\.venv\Scripts\python.exe -m l20_sim smoke --hand left --csv data\sample_open_fist.csv --frames 2000 --log data\logs\mujoco-left-verification.jsonl
.\.venv\Scripts\python.exe -m l20_sim smoke --hand right --csv data\sample_open_fist.csv --frames 2000 --log data\logs\mujoco-right-verification.jsonl
```

Expected: both models report 21 actuators; both smoke runs exit zero; a log-analysis command confirms finite values, no limit violation, settled max velocity `< 0.1 rad/s`, and settled RMS error `< 0.02 rad`.

- [ ] **Step 4: Run the dual-window GUI check**

Run: `.\.venv\Scripts\python.exe -m l20_sim run --hand right --csv data\sample_open_fist.csv --loop --frames 1200`  
Expected: the MuJoCo hand and four-panel point-line trajectory window both open, the vertical cursor advances with playback, the hand returns to the open pose without sustained oscillation, and both windows close without an orphan Python process.

- [ ] **Step 5: Record evidence and commit documentation**

Write exact versions, commands, exit codes, test count and measured stability maxima into `docs/verification.md`.

```powershell
git add README.md docs/verification.md scripts/setup_windows.ps1
git commit -m "docs: add verified MuJoCo L20 usage"
```

- [ ] **Step 6: Run final clean-tree verification**

Run:

```powershell
git status --short
.\.venv\Scripts\python.exe -m pytest -q
.\.venv\Scripts\python.exe -m l20_sim validate --hand both
```

Expected: working tree is clean, the full suite passes, and both hands validate.
