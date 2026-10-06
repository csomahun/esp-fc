# Separate FLOW height and continuous stationary damping

Implementation is complete; real 20->50->20 hardware replay is still pending.
No recording was found in the repository or available text attachments. Therefore
no real-capture peak, plateau, delay, return error, or accuracy claim is made.
The defaults below are provisional diagnostic starting points, not measured tuning.
Nothing has been flashed or applied to the aircraft.

## FLOW scaling path

```
raw fused relative height
 -> median of three samples
 -> PT1, alpha = dt / (tau + dt), tau default 0.4 s
 -> camera ground offset added ONCE
 -> existing FLOW height selection/scaling
```

The filter samples completed native barometer-driven observer updates (~30 Hz),
using actual elapsed time. It does not advance when read repeatedly by the
scheduler. The first valid value seeds all three median entries and the PT1;
reset/reacquisition/divergence recovery and source transitions reinitialize the
filter to avoid carrying invalid old state. Existing bounded sensor-timeout and
height validity checks still gate FLOW. Invalid/nonfinite raw height or filtered
output cannot become valid through smoothing. The existing explicit height
override remains unchanged.

The raw fused height and velocity remain in `HeightTelemetry.height/velocity`,
observer traces, debug and captures. The takeoff gate still uses the existing raw
relative-height estimate. Only automatic height for FLOW scaling uses the new
filtered value. Horizontal scales, rotational coefficients, velocity PI, motors,
mixer and PID are untouched. Existing EEPROM configuration is unchanged.

`height_capture` rows now additionally contain `flow_filtered_relative_m`.
`height_status` / `height_compare` show raw fused, median, filtered relative and
FLOW camera heights. `flow_height_debug` identifies the actual selected FLOW
value and documents the updated filtered-height-plus-offset equation.

## Stationary does not imply ground contact

There is no physical ground-contact sensor in this repository. `groundConfirmed`
is conservative reference-position evidence: established by successful ground
calibration under the existing startup-on-ground assumption. It is latched false
on observed motion/arming or when filtered barometer leaves the reference band
(`abs(height) > height activation threshold`, currently default 0.12 m). A quiet
elevated plateau or a return near zero does NOT set it true again. A new ground
calibration is required. Pressure noise can conservatively revoke this evidence.
Do not interpret it as an independent landing/contact detector.

While disarmed and stationary for the existing 500 ms dwell:

- Ground reference still confirmed: existing zero-velocity/barometer anchor.
- Ground reference NOT confirmed: no stationary height snap and no acceleration
  bias integration. With dt in seconds:

```
decay = exp(-dt / tau_v)              # default tau_v = 0.3 s
height += previous_velocity * tau_v * (1 - decay)
velocity = previous_velocity * decay
```

This integrates the decaying velocity continuously instead of dropping its
remaining displacement or retaining velocity forever. At barometer updates:

```
Kh = 1 - exp(-baro_dt / tau_position) # provisional tau_position = 2 s
height += Kh * (filtered_baro_height - height)
Kv = 0                              # no stationary baro kick into velocity
```

The existing stationary-velocity divergence test is restricted to confirmed
ground, so it cannot force a barometer snap during this intentional damping.
Other nonfinite/divergence safety limits and explicit invalid-state recovery
remain. Recovery and fallback initialization can still reset invalid state;
continuity here describes NORMAL valid stationary operation, not hiding faults.
The existing armed/nonstationary observer equations are unchanged.

A residual 0.4 m/s velocity can still contribute up to 0.12 m displacement at
0.3 s damping time. That is why real replay is necessary before calling these
constants satisfactory; smoothing alone cannot prove the requested accuracy.

## Runtime diagnostic controls

Use these standalone CLI commands, disarmed and outside a capture:

```
height_flow_filter_tau 0.4
height_stationary_damping_tau 0.3
height_stationary_position_tau 2
height_status
```

Units are seconds. FLOW and velocity tau ranges are 0.05..2; slow-position tau
range is 0.5..10. These NEW diagnostic settings are deliberately runtime-only,
reset at reboot, and not saved by `save`. Existing persisted FLOW HOLD parameters
are unaffected. Changing tau preserves the current state. Do not mistake these
commands for saved aircraft calibration.

## Before/after replay and metrics

`tools/height_replay.py` now outputs before-height/velocity, after raw fused height,
and after FLOW-filtered relative height. The host-only
`tools/replay/HeightEstimatorBeforeFlowSmoothing.h` preserves the previous
stationary-anchor/no-prediction policy for the comparison. It is not firmware.
Both receive identical raw sensor inputs and the same baseline/observer settings.
The after-only diagnostic tau can be varied, for example:

```
python tools/height_replay.py capture.csv --output replay.csv --set height_flow_filter_tau=0.4 --set height_stationary_damping_tau=0.3
```

The CSV sensor schema remains documented in HEIGHT-OBSERVER-FIX.md. A 10 Hz
height-only recording can show observed height performance, but cannot recreate
missing high-rate acceleration/attitude history for an exact observer replay.

`tools/height_step_compare.py` reads replay CSV and requires externally supplied
movement/plateau times (seconds in the recording timestamp domain):

```
python tools/height_step_compare.py replay.csv --rise-time 10 --fall-time 15 --start-window 8 9 --plateau-window 12 14 --return-window 18 20
```

Those times are EXAMPLES, not inferred hardware event times. For before raw,
after raw and after FLOW it reports peak, high plateau mean/error relative to
0.50 m, rise/fall delay to the first 0.35 m crossing, and returned mean minus
initial mean. Missing crossings are null; invalid/missing plateau data are
rejected. Delays cannot be honestly measured without actual motion timing.

Real capture result table (pending input):

| Metric | Before | After raw | After FLOW |
|---|---|---|---|
| Peak | Not available | Not available | Not available |
| High plateau mean (nominal 0.50 m) | Not available | Not available | Not available |
| Rise / fall delay | Not available | Not available | Not available |
| Return-to-start error | Not available | Not available | Not available |

The +/-0.05..0.10 m target, transient overshoot and acceptable latency remain
hardware-validation requirements, not claims justified by a synthetic step.

## Changed files and validation

Firmware: HeightEstimator.h, HeightSettings.h (runtime telemetry only),
HeightCapture.h and Cli.h. Tests: test_height_estimator.cpp. Host replay:
height_replay.cpp, replay/HeightEstimatorBeforeFlowSmoothing.h and
height_step_compare.py. Documentation: this file.

Tests cover exact PT1 coefficient and median behavior, preserving raw fused state,
single offset application, invalid-state gating, exponential velocity/displacement
updates, no elevated stationary snap, slow convergence and ground-evidence latch.
Synthetic replay and metric checks do not substitute for the missing recording.

Validation:

- Full suite: 320/320 passing across 14 suites.
- Final targeted height suite after validity/source guards: 38/38 passing.
- Deterministic 65-second replay self-test: pass.
- Step-metric synthetic checks and invalid-input rejection: pass.
- ESP32-S3 build: SUCCESS; static RAM 202656 bytes (61.8%), flash 1032273
  bytes (15.8%). Nothing flashed.
- Real 20->50->20 replay: BLOCKED by missing recording and movement timestamps.
  The requested error/overshoot/latency target is not yet validated.

## Real recording now available

The earlier missing-fixture limitation is superseded by [the real recorded-data analysis](HEIGHT-REAL-REPLAY.md). Native observer history is still absent from that old 10 Hz capture; the new native recorder addresses the next hardware run.
