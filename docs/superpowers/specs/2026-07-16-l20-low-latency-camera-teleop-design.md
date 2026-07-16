# L20 Low-Latency Camera Teleoperation Design

Date: 2026-07-16  
Status: approved by the user on 2026-07-16

## Goal

Improve how quickly the simulated LinkerHand L20 follows a human hand seen by
the camera, while preserving the existing MediaPipe, MANO, dex-retargeting,
official URDF mapping, safety arbitration, MuJoCo, GUI, and hardware-disabled
architecture.

The change is intentionally camera-specific. Manual controls, replay, generic
data gloves, SpringVR, ROS2 placeholders, the 150 ms watchdog, the 30 Hz command
arbiter, and all hardware-output boundaries retain their current behavior.

## Measured Baseline

The current camera path contains three deliberate smoothing stages:

1. The dex-retargeting low-pass filter uses `alpha=0.2`. At a 30 Hz camera rate,
   a step reaches 90% after 11 frames, approximately 366.7 ms.
2. The camera-only raw command smoother uses `1800 raw-unit/s`. A full 255-unit
   command transition takes approximately 141.7 ms.
3. The unchanged official MuJoCo position-actuator model reaches 90% of an
   index-finger step in approximately 164 ms on this workstation.

The fixed low-pass filter is the largest avoidable software delay. The MuJoCo
actuator parameters are deliberately not changed because they are shared by all
input modes and are part of the existing stability baseline.

## Chosen Design

The two existing camera-specific smoothing parameters will be moderately
increased:

- `config/dex_l20_left.yaml` and `config/dex_l20_right.yaml`:
  `low_pass_alpha` changes from `0.2` to `0.35`.
- `OfficialRuntime` camera smoothing changes from `1800 raw-unit/s` to
  `3000 raw-unit/s`.

At 30 Hz, `alpha=0.35` reaches 90% in 6 frames, approximately 200 ms. A full
raw-command transition at `3000 raw-unit/s` takes 85 ms. The two software
stages therefore remove approximately 223 ms from a worst-case full-range
transition without bypassing either filter.

More aggressive fixed values (`alpha=0.5`, `3600 raw-unit/s`) were rejected
because they expose more MediaPipe and optimizer jitter. A new adaptive filter
was rejected for this iteration because it introduces additional tuning state
and failure modes when the measured problem can be addressed through the
existing interfaces.

## Data Flow and Safety

The data flow remains:

```text
camera/video -> MediaPipe 21 points -> MANO/palm-local geometry
-> WSL dex-retargeting with L20 URDF -> named q16 -> official raw20
-> 30 Hz arbiter + 150 ms watchdog -> camera command smoother
-> official q21/mimic expansion -> MuJoCo position actuators
```

No queue sizes, timestamp checks, sequence checks, hand selection, neutral
direction mapping, joint limits, watchdog transitions, ARM/DISARM behavior,
or hardware-output settings change. Tracking loss must continue to hold and
disarm the camera path within the existing watchdog boundary.

## Interfaces and Configuration

The implementation will give the camera response parameters named constants in
their existing owning modules so tests and documentation do not depend on
duplicated literals. No new command-line option is added: the improved response
becomes the tested camera default for both live camera and sample-video input.

The WSL configuration remains compatible with dex-retargeting's existing
`low_pass_alpha` schema. No changes are made to upstream packages or the pinned
URDF and mesh assets.

## Verification

Tests must prove:

- both left and right vector configurations use `low_pass_alpha=0.35`;
- a fixed-filter step reaches at least 90% within 6 frames and does not
  overshoot;
- camera runtime uses `3000 raw-unit/s` while manual, glove, SpringVR, replay,
  and other modes retain `600 raw-unit/s`;
- a full camera raw-command transition completes within 43 simulation steps at
  the 2 ms MuJoCo timestep (86 ms maximum);
- the 30 Hz arbiter and 150 ms watchdog tests remain unchanged and passing;
- the full automated suite, `compileall`, `git diff --check`, both-hand WSL
  validation, and a finite sample-video smoke run pass;
- sample-video diagnostics still report hand landmarks, control commands,
  `moved=true`, clean child-process shutdown, and
  `hardware_output=false`.

The final manual acceptance is visual: a live hand should feel more immediate
without renewed high-speed oscillation when held still or fully open. Automated
tests do not claim to replace this operator perception check.

