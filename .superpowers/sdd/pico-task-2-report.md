# PICO Task 2 Implementation Report

## Status

PASS — the pure PICO health and direct position-retargeting modules are implemented, focused tests pass, and the full repository suite passes.

Branch: `codex/pico4-ultra-hand-tracking`

Commit subject: `feat: retarget PICO hand joints to L20`

The report is included in that commit; the final commit hash is reported in the task handoff because a commit cannot contain its own hash.

## TDD Evidence

### Health RED

Command:

```text
.\.venv\Scripts\python.exe -m pytest tests/official/test_pico_health.py -q
```

Expected failure:

```text
E   ModuleNotFoundError: No module named 'l20_official.pico_health'
ERROR tests/official/test_pico_health.py
1 error in 0.27s
```

An earlier preflight invocation used the system Python 3.13 and stopped before test collection with `No module named pytest`. Repository inspection found the existing `.venv` with pytest 8.4.1; all recorded RED/GREEN and verification runs use that environment.

### Health GREEN

Command:

```text
.\.venv\Scripts\python.exe -m pytest tests/official/test_pico_health.py -q
```

Output:

```text
.....                                                                    [100%]
5 passed in 0.14s
```

### Retargeting RED

Command:

```text
.\.venv\Scripts\python.exe -m pytest tests/official/test_pico_retargeting.py -q
```

Expected failure:

```text
E   ModuleNotFoundError: No module named 'l20_official.pico_retargeting'
ERROR tests/official/test_pico_retargeting.py
1 error in 0.29s
```

### Retargeting first GREEN attempt

Command:

```text
.\.venv\Scripts\python.exe -m pytest tests/official/test_pico_retargeting.py -q
```

Output:

```text
......F.......                                                           [100%]
FAILED tests/official/test_pico_retargeting.py::test_four_finger_side_spread_has_signed_palm_plane_lateral_motion
1 failed, 13 passed in 0.60s
```

The negative ring/little lateral values were incorrectly passed through the `[0, 1]` metric-normalization clamp. A separate signed `[-1, 1]` clamp fixed only the published lateral diagnostic path.

### Retargeting GREEN

Command:

```text
.\.venv\Scripts\python.exe -m pytest tests/official/test_pico_retargeting.py -q
```

Output:

```text
..............                                                           [100%]
14 passed in 0.52s
```

## Verification

Focused Task 2 command:

```text
.\.venv\Scripts\python.exe -m pytest tests/official/test_pico_health.py tests/official/test_pico_retargeting.py -q
```

Output:

```text
...................                                                      [100%]
19 passed in 0.52s
```

Full suite command:

```text
.\.venv\Scripts\python.exe -m pytest -q
```

Output:

```text
........................................................................ [ 14%]
........................................................................ [ 29%]
........................................................................ [ 44%]
........................................................................ [ 59%]
........................................................................ [ 74%]
........................................................................ [ 89%]
.................................................                        [100%]
481 passed in 22.47s
```

`git diff --cached --check` also completed with exit code 0 and no output.

## Files

- `src/l20_official/pico_frames.py` — immutable health, joint metric, and retarget result data.
- `src/l20_official/pico_health.py` — per-hand sequence continuity, loss accounting, rolling FPS, local receive-time age, tracked state, and 150 ms stale detection.
- `src/l20_official/pico_retargeting.py` — pose/scale-invariant anatomical geometry and official L20 mapping.
- `tests/official/pico_packets.py` — synthetic PICO frame and anatomical hand builders.
- `tests/official/test_pico_health.py` — health monitor RED/GREEN coverage.
- `tests/official/test_pico_retargeting.py` — geometry, mirroring, bounds, metrics, and rejection coverage.
- `.superpowers/sdd/pico-task-2-report.md` — this implementation report.

## Self-review

- Health snapshots are frozen and use a bounded deque of accepted local `received_at` values. `snapshot(now)` trims only the rolling window and does not change lifetime counters.
- Sequence state is independent per hand and uses uint32 modulo deltas. Duplicates and values in the backward half-range are rejected without advancing accepted stream state; forward gaps across wrap increment `dropped`.
- Tracking-lost frames remain valid stream observations and update sequence/FPS/source/tracked status, but do not refresh the age of the last usable tracked pose. With no accepted tracked pose, health is stale.
- The palm basis uses Wrist, Palm, IndexProximal, and LittleProximal, with Gram-Schmidt orthogonalization and explicit left-hand normal correction.
- All segment measurements use normalized vectors. Lateral/opposition and proximal out-of-plane flexion use `atan2`; inter-segment bends use a dot product clamped before `acos`.
- Explicit pre-limit deadzones feed each metric's `deadzone` flag. Requested q16 values are compared with official URDF limits for `saturated`, then every q16 value is passed through `OfficialL20Mapper.to_command20`.
- Mapping starts from the existing official open raw20 reference. Slots 11–14 stay `255.0` through `OfficialCommand20`.
- Synthetic tests cover every finger, four-finger signed spread, thumb opposition, left/right mirror equivalence, translation/rotation/scale invariance, official limits, missing joints, hand mismatch, untracked input, and degenerate palm geometry.
- No runtime, CLI, UI, receiver, service, or hardware-output code was modified or connected.

## Issues

No unresolved implementation issues. The only environment issue was the system `python` launcher selecting Python 3.13 without pytest; the repository's existing `.venv` was used instead.

## Important Review Follow-up

Follow-up commit subject: `fix: correct PICO sequence wrap and thumb joints`

### uint32 sequence RED

Command:

```text
.\.venv\Scripts\python.exe -m pytest tests/official/test_pico_health.py -q
```

Expected failures:

```text
FAILED tests/official/test_pico_health.py::test_uint32_sequence_wrap_is_strictly_forward
FAILED tests/official/test_pico_health.py::test_sequence_wrap_counts_gaps_and_rejects_duplicate_or_old_frames
2 failed, 5 passed in 0.23s
```

The ordinary `new <= old` comparison rejected both `0xffffffff -> 0` and the forward gap `0xfffffffe -> 1`.

### uint32 sequence GREEN

The accepted delta is now `(new - old) & 0xffffffff`: `1..0x7fffffff` is forward, `delta - 1` counts dropped frames, and zero or the backward half-range is rejected.

```text
.......                                                                  [100%]
7 passed in 0.12s
```

### Thumb MCP/IP RED

Command:

```text
.\.venv\Scripts\python.exe -m pytest tests/official/test_pico_retargeting.py -q
```

Expected failures:

```text
FAILED tests/official/test_pico_retargeting.py::test_thumb_mcp_flexion_drives_joint2_without_cross_wiring_joint3
FAILED tests/official/test_pico_retargeting.py::test_thumb_ip_flexion_drives_joint3_without_cross_wiring_joint2
2 failed, 14 passed in 0.67s
```

The MCP-only q16 deltas were joint2 `0.0`, joint3 `0.275`; the IP-only joint3 delta was also averaged down to `0.275`.

### Thumb MCP/IP GREEN

The first thumb inter-segment bend now directly drives `thumb_joint2` (MCP), and the second directly drives `thumb_joint3` (IP). The absolute metacarpal out-of-plane angle remains only in the aggregate finger-flexion diagnostic.

```text
................                                                         [100%]
16 passed in 0.59s
```

### Follow-up verification

Focused command:

```text
.\.venv\Scripts\python.exe -m pytest tests/official/test_pico_health.py tests/official/test_pico_retargeting.py -q
```

Output:

```text
.......................                                                  [100%]
23 passed in 0.56s
```

Full suite command:

```text
.\.venv\Scripts\python.exe -m pytest -q
```

Output:

```text
........................................................................ [ 14%]
........................................................................ [ 29%]
........................................................................ [ 44%]
........................................................................ [ 59%]
........................................................................ [ 74%]
........................................................................ [ 89%]
.....................................................                    [100%]
485 passed in 22.85s
```

Follow-up self-review: the changes remain limited to PICO health, PICO position retargeting, their synthetic test helper/tests, and this report. Runtime/CLI/UI/hardware paths remain untouched.
