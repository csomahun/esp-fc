# FLOW_ROLL diagnostic

Diagnostic-only debug mode **72**, appended after PITCH_AUTHORITY71. Existing modes,
FLOW_PITCH output, rejection enum and persistence schema7 are unchanged. No gain,
mapping, guard, estimator, I2C, mixer, receiver or mode behavior changes.

## Why this mode

FLOW_LATERAL already shows lateral velocity and correction but does not capture the
final desired roll at the injection point. FLOW_ROLL records that complete chain.
The supplied225019 logs use FLOW_PITCH63 and levelPID10,0,0. The base file selects
ANGLE throughout its armed portion; `(1)` mixes ANGLE and rate mode; `(2)` and `(3)`
do not select ANGLE and have no active FLOW pitch correction. In the base recording,
around9s from its first row, measured roll rate is-114deg/s versus requested+6deg/s.
That shows a roll tracking departure, not its cause: lateral velocity and applied
roll offset are absent from that mode. Physical drift direction/impact time cannot
be established from this observation alone.

## Exact fields

| Field | Value | Scaling |
|---|---|---|
| debug[0] | Cached lateral velocity eligible for VELOCITY_PI; zero when unavailable | m/s x1000 |
| debug[1] | Actual FLOW roll offset passed into the ANGLE target | degrees x1000 |
| debug[2] | Pilot/base desired roll captured before addition | degrees x100 |
| debug[3] | Final desired roll captured after addition | degrees x100 |
| debug[4] | Measured firmware roll attitude | degrees x100 |
| debug[5] | Current incoming velocity rejection enum | unchanged integer code |
| debug[6] | Cached accepted velocity age | ms, saturated32767 |
| debug[7] | Flags below | unsigned low byte in signed int16 |

All float conversions saturate safely to signed16-bit. Nonfinite float values use0,
as in existing diagnostics. Age defaults to UINT32_MAX with no cache, which logs as
32767. An expired cache can still show its age; bit3 determines current eligibility.
No units should be inferred from an invalid field without consulting the flags.

Flags:

| Bit | Meaning |
|---|---|
| 0 | flow_hold_enable |
| 1 | VELOCITY_PI selected |
| 2 | Current incoming velocity sample valid |
| 3 | Cache fresh and velocity eligible for control |
| 4 | Roll PI active, enabled and actually eligible in ANGLE |
| 5 | ANGLE actually active |
| 6 | AIRMODE selected |
| 7 | Active roll correction held from the cached accepted sample |

Bit2 is current-sample validity, not a one-loop arrival pulse. On transient yaw/tilt
rejection bit2 can clear while bit3/4/7 remain set until the existing cache timeout.
This is expected persistence, not acceptance of a rejected sample. Rejection18 is
YAW_RATE_EXCEEDED;19 is TILT_EXCEEDED. The mode reads the existing corrected enum
from the controller input telemetry, not a separately inferred reason.

In rate mode no ANGLE injection occurs: base/final/correction diagnostic angles
are0, bit5 clear. They do not represent an active zero-degree attitude command.
In DIRECT mode bit1/4 clear, but debug[1] still truthfully reports any actual DIRECT
FLOW offset added in ANGLE; it must not be mistaken for a velocity PI output.
Pilot override can clear bit4 even with an eligible velocity cache.

## Capture points and synchronization

`Controller::outerLoop` calls the unchanged `updateFlowHold`, then builds a local
FlowRollDiag. It captures `state.desiredAngle.x` before adding `flowOffset.roll`,
records that exact offset, and captures `state.desiredAngle.x` again after addition.
It does not reconstruct the base by subtraction or recompute a proportional term.
The same iteration supplies attitude, velocity/cache/guard telemetry and flags.
After the existing outer PID updates, it captures actual desired roll rate and
gyro roll rate, stores the controller-owned snapshot, and publishes it to a
dedicated mailbox. Blackbox uses that controller snapshot; CLI reads a coherent
mailbox copy rather than separately reading fields across tasks.

This snapshot does not mutate control state or advance filters/caches. Its timestamp
identifies the last completed outer-loop iteration; a stopped/skipped controller
does not manufacture a new observation. The diagnostic targets the multicopter
outerLoop path, not the separate gimbal/robot controller.

## Commands

Select on the user-installed firmware:

```text
set debug_mode = FLOW_ROLL
save
```

Read-only named snapshot:

```text
flow_roll_debug
```

It prints timestamp_us, lateral_velocity_mps, flow_roll_correction_deg,
base_desired_roll_deg, final_desired_roll_deg, measured_roll_deg,
desired_roll_rate_dps, gyro_roll_rate_dps, velocity_valid, cached_velocity_valid,
cached_velocity_age_ms, correction_active, correction_held, rejection_reason,
angle_active, airmode_selected, flow_hold_enable and control_mode.
Standard setpoint[0]/gyroADC[0] provide roll rates in Blackbox; no extra debug
fields are consumed. Use ANGLE for the intended hold test; AIRMODE alone remains
insufficient. No settings were applied to hardware during implementation.

Expected verified convention: rightward lateral velocity positive -> negative
roll correction. Read the actual base+correction and final angle to see whether
that command is applied, then compare actual attitude/rate. The log does not itself
prove physical translation or thrust.

## Files and verification

- New `lib/Espfc/src/Blackbox/FlowRollDiag.h`: snapshot and encoder.
- `lib/Espfc/src/Controller.cpp`: actual injection-point capture.
- `lib/Espfc/src/Model.h`: runtime snapshot and mailbox; no saved-layout changes.
- `lib/Espfc/src/ModelConfig.h`, `lib/betaflight/src/platform.h`: append enum72.
- `lib/Espfc/src/Blackbox/Blackbox.cpp`: output the snapshot in the new mode.
- `lib/Espfc/src/Cli.h`: mode choice, command and help.
- `test/test_flow_hold/test_flow_hold.cpp`: actual-controller injection/sign tests,
  nonzero pilot addition, enable/mode/ANGLE gates, cached hold/timeout, rejection
  propagation and recovery, mailbox consistency, safe conversion/nonmutation,
  enum stability. Existing velocity guard tests exercise actual yaw/tilt generation.
- This document.

Verification logs: `.pio/flow-roll-tests.log` and `.pio/flow-roll-build.log`.
Complete native suite:366/366 passed. ESP32-S3:SUCCESS; RAM254184/327680 bytes,
flash1060381/6553600 bytes. The three new test groups exercise the actual controller
and encoder; the complete suite includes unchanged yaw/tilt recovery regressions.
Nothing flashed. This change does not claim to fix rightward drift.
