# L20 Simulation Platform Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Build a reliable offline-capable Python/PyBullet platform that loads the official LinkerHand L20 models, maps official 20-slot commands to 16 independent joints, plays presets and CSV trajectories, visualizes motion, records measured state, and reserves safe hardware interfaces.

**Architecture:** A `src/l20_sim` package separates protocol validation, URDF inspection, mapping, motion sources, trajectory/safety processing, PyBullet control, logging, and CLI orchestration. Official L20 assets and preset data are vendored with provenance so normal use is network-independent; PyBullet GUI and DIRECT modes share one backend path.

**Tech Stack:** Python 3.10+, PyBullet 3.2.7, pytest 8.x, standard-library XML/CSV/JSON/argparse/dataclasses.

## Global Constraints

- Runtime must not require ROS2, CAN, PCAN, SocketCAN, NumPy, or a network connection.
- Use official `linker-bot/linkerhand-sim` L20 URDF/mesh assets and `linker-bot/linkerhand-ros2-sdk` L20 preset values.
- Preserve `command20` as 20 values in 0–255; slots 11–14 are reserved and normalized to 255.
- Discover PyBullet joint indices by name only; never expose hard-coded numeric joint indices in mapping or application code.
- Parse and explicitly command all five URDF mimic relationships.
- Support Windows PowerShell and Ubuntu/WSL with Python 3.10 or newer.
- Hardware output remains disabled and cannot send commands in this phase.

---

## File Map

- `pyproject.toml`: package metadata, runtime dependency and pytest configuration.
- `src/l20_sim/protocol.py`: immutable validated `L20Command20` and protocol constants.
- `src/l20_sim/model.py`: URDF dataclasses, mesh checks, joint/mimic inspection and model validation.
- `src/l20_sim/mapping.py`: direction-aware command20-to-q16 mapping and q16-to-q21 mimic expansion.
- `src/l20_sim/sources.py`: `MotionSource`, preset and CSV implementations.
- `src/l20_sim/trajectory.py`: minimum-jerk sampling, sample CSV generation and rate limiting.
- `src/l20_sim/backend.py`: `HandBackend`, `PyBulletBackend`, state snapshot and disabled hardware backend.
- `src/l20_sim/recorder.py`: JSON Lines frame recorder.
- `src/l20_sim/app.py`: simulation loop and keyboard controls.
- `src/l20_sim/cli.py`: `validate`, `generate-sample`, `smoke`, and `run` commands.
- `assets/l20/{left,right}`: official URDF and mesh files.
- `data/official_presets.json`: official L20 actions with source metadata.
- `data/sample_open_fist.csv`: generated online-source sample input.
- `tests/`: unit, integration and CLI tests.

### Task 1: Package and L20 protocol core

**Files:**
- Create: `pyproject.toml`
- Create: `src/l20_sim/__init__.py`
- Create: `src/l20_sim/protocol.py`
- Test: `tests/test_protocol.py`

**Interfaces:**
- Produces: `L20_ACTIVE_SLOTS: tuple[int, ...]`, `L20_Q16_NAMES: tuple[str, ...]`, `L20Command20.from_values(values, *, clamp=False)`, `L20Command20.values`.

- [ ] Write tests asserting exactly 20 finite numeric values, rejection of wrong lengths/out-of-range values, optional clamping, four reserved slots normalized to 255, and the exact 16-slot/name order from the approved design.
- [ ] Run `python -m pytest tests/test_protocol.py -v`; expect collection/import failure because `l20_sim.protocol` does not exist.
- [ ] Add packaging and implement the frozen command value object. `from_values` must convert to float, reject booleans/NaN/infinity, optionally clamp with `min(255.0, max(0.0, value))`, and replace indices 11–14 with `255.0`.
- [ ] Run `python -m pytest tests/test_protocol.py -v`; expect all protocol tests to pass.
- [ ] Commit with `git commit -am "feat: add L20 protocol model"` after adding new files.

### Task 2: Official assets, provenance and URDF validation

**Files:**
- Create: `assets/l20/left/linkerhand_l20_left.urdf`
- Create: `assets/l20/left/meshes/*.STL`
- Create: `assets/l20/right/linkerhand_l20_right.urdf`
- Create: `assets/l20/right/meshes/*.STL`
- Create: `assets/UPSTREAM.md`
- Create: `LICENSES/linkerhand-sim-LICENSE`
- Create: `src/l20_sim/paths.py`
- Create: `src/l20_sim/model.py`
- Test: `tests/test_model.py`

**Interfaces:**
- Produces: `asset_root() -> Path`, `urdf_path(hand: str) -> Path`, `inspect_urdf(path: Path) -> UrdfModel`, `validate_l20_model(path: Path) -> UrdfModel`.
- `UrdfModel` exposes `joints`, `revolute`, `fixed`, `mimics`, `independent_revolute`, and `mesh_paths`.

- [ ] Fetch exact upstream revisions read-only, copy only official L20 left/right URDF and referenced meshes, copy the upstream license, and write repository URLs plus commit hashes to `assets/UPSTREAM.md`.
- [ ] Write tests requiring both model files and all referenced meshes, 26 total joints, 21 revolute joints, 5 fixed joints, 5 mimic joints and 16 independent revolute joints per hand. Add a temporary malformed URDF test that reports a missing mesh by name.
- [ ] Run `python -m pytest tests/test_model.py -v`; expect import failure for `l20_sim.model`.
- [ ] Implement XML inspection with `xml.etree.ElementTree`; resolve mesh filenames relative to each URDF, parse joint limit/mimic multiplier/offset, and return actionable `ModelValidationError` messages.
- [ ] Run `python -m pytest tests/test_model.py -v`; expect all model tests to pass.
- [ ] Commit the assets, provenance, parser and tests with `git commit -m "feat: vendor and validate official L20 models"`.

### Task 3: Protocol-to-joint mapping

**Files:**
- Create: `src/l20_sim/mapping.py`
- Create: `config/l20_mapping.json`
- Test: `tests/test_mapping.py`

**Interfaces:**
- Consumes: `L20Command20`, `UrdfModel`.
- Produces: `L20Mapper.for_hand(hand, model)`, `to_q16(command) -> dict[str, float]`, `expand_mimics(q16) -> dict[str, float]`, `to_command20(q16) -> L20Command20`.

- [ ] Write tests for endpoint mapping of all 16 active slots, round-trip tolerance below `1e-6`, distinct left/right direction handling, and mimic results including the official approximately `1.06399` finger multiplier read from URDF.
- [ ] Run `python -m pytest tests/test_mapping.py -v`; expect import failure for `l20_sim.mapping`.
- [ ] Implement mapping from named joint bounds/direction metadata. Each target angle must be clamped to the URDF joint limit. Expand mimic targets with `target = multiplier * source + offset`, then clamp them to their own URDF limits.
- [ ] Run `python -m pytest tests/test_mapping.py -v`; expect all mapping tests to pass.
- [ ] Commit with `git commit -m "feat: map L20 commands to named URDF joints"`.

### Task 4: Official presets, CSV source, interpolation and safety

**Files:**
- Create: `data/official_presets.json`
- Create: `src/l20_sim/sources.py`
- Create: `src/l20_sim/trajectory.py`
- Create: `tools/generate_sample.py`
- Generate: `data/sample_open_fist.csv`
- Test: `tests/test_sources.py`
- Test: `tests/test_trajectory.py`

**Interfaces:**
- Produces: `MotionSample(timestamp, command, gesture_name, source)`, `PresetSource`, `CsvSource`, `minimum_jerk(a, b, alpha)`, `generate_trajectory(...)`, `CommandRateLimiter.apply(command, dt)`.

- [ ] Copy all current official L20 preset arrays from the pinned SDK revision into JSON with upstream file/commit metadata. Validate every array through `L20Command20` at load time.
- [ ] Write tests for preset discovery, unknown preset errors, CSV schema/round-trip, monotonic timestamps, minimum-jerk exact endpoints, zero endpoint slope, configurable playback speed, looping, pause/single-step state, and per-cycle slot delta limits.
- [ ] Run `python -m pytest tests/test_sources.py tests/test_trajectory.py -v`; expect import failures.
- [ ] Implement sources and trajectory utilities using only standard-library modules. CSV columns must be `timestamp,slot_00,...,slot_19,gesture_name,source`.
- [ ] Generate a deterministic 100 Hz `open -> fist -> open` sample with two seconds per transition and verify it can be loaded entirely.
- [ ] Run `python -m pytest tests/test_sources.py tests/test_trajectory.py -v`; expect all tests to pass.
- [ ] Commit with `git commit -m "feat: add official motions and trajectory playback"`.

### Task 5: PyBullet backend, measured state and recorder

**Files:**
- Create: `src/l20_sim/backend.py`
- Create: `src/l20_sim/recorder.py`
- Test: `tests/test_backend.py`
- Test: `tests/test_recorder.py`

**Interfaces:**
- Produces: `HandBackend` protocol, `BackendState`, `PyBulletBackend(hand, gui=False, time_step=1/240)`, `DisabledHardwareBackend`, `FrameRecorder`.
- `PyBulletBackend` provides `load()`, `command(q21)`, `step()`, `get_state()`, `shutdown()` and context manager methods.

- [ ] Write DIRECT-mode tests that load both hands, assert joint-name coverage, command two distinct poses, step physics, read finite actual positions, and prove the mapping remains correct when dictionary order changes. Test idempotent shutdown and disabled hardware rejection.
- [ ] Write recorder tests that parse each JSONL line and require every approved log field without serializing NaN/Infinity.
- [ ] Run `python -m pytest tests/test_backend.py tests/test_recorder.py -v`; expect import failures.
- [ ] Implement one PyBullet client per backend instance, fixed base loading, named joint discovery via `getJointInfo`, conservative position control gains/forces bounded by URDF effort, actual state via `getJointState`, contacts via `getContactPoints`, and deterministic cleanup.
- [ ] Implement JSONL recording with explicit dictionaries/lists and `allow_nan=False`.
- [ ] Run `python -m pytest tests/test_backend.py tests/test_recorder.py -v`; expect all tests to pass.
- [ ] Commit with `git commit -m "feat: control L20 in PyBullet and record measured state"`.

### Task 6: Application loop, CLI, documentation and release verification

**Files:**
- Create: `src/l20_sim/app.py`
- Create: `src/l20_sim/cli.py`
- Create: `src/l20_sim/__main__.py`
- Create: `README.md`
- Create: `.gitignore`
- Test: `tests/test_cli.py`
- Test: `tests/test_app.py`

**Interfaces:**
- Produces: `SimulationApp`, `main(argv: Sequence[str] | None = None) -> int`, console script `l20-sim`.

- [ ] Write tests for `validate --hand left/right`, `generate-sample`, `smoke --hand left/right`, invalid hand/action/CSV errors, finite-frame application shutdown and e-stop preventing subsequent commands.
- [ ] Run `python -m pytest tests/test_cli.py tests/test_app.py -v`; expect import failures.
- [ ] Implement argparse subcommands, a finite-frame option for automation, GUI keyboard controls (space pause, period single-step, `l` loop, plus/minus speed, `e` emergency stop, `q` quit), frame logging and terminal status.
- [ ] Write README commands for venv creation, editable install, validation, sample generation, DIRECT smoke, GUI preset and GUI CSV runs on PowerShell and Ubuntu/WSL. Document controls, output paths, architecture, provenance, limitations and hardware safety.
- [ ] Run `python -m pytest -q`; expect all tests to pass.
- [ ] Create a fresh `.venv`, run `python -m pip install -e ".[dev]"`, then run both model validations, regenerate the sample, run left/right DIRECT smoke and launch GUI with a finite frame count. Record exact commands and observed outcomes in `docs/verification.md`.
- [ ] Inspect `git diff --check`, `git status --short`, and ensure no virtualenv, cache or generated runtime log is tracked.
- [ ] Commit with `git commit -m "feat: deliver runnable L20 simulation platform"`.

## Plan Self-Review

- Every requirement in the approved specification maps to Tasks 1–6.
- Runtime paths and public interfaces are consistent across tasks.
- ROS2, large external datasets and live hardware remain explicitly outside the executable runtime.
- The online input requirement is satisfied by pinned official SDK L20 presets and the generated sample CSV.
- GUI behavior shares the tested PyBullet backend and application loop used by DIRECT smoke tests.
