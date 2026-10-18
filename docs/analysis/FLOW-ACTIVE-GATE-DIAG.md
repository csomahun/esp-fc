# FLOW active gate audit (2026-10-16)

## Finding and scope

The reported 0?4% active rate cannot be assigned a physical cause without the
corresponding flight log. Good gyro coverage in a separate flight does not prove
all other gates passed simultaneously in the FLOW_VELOCITY_PI flight. No gains,
validity thresholds, estimator acceptance criteria, DIRECT behavior, calibration,
rotation coefficients, FLOW scales or yaw trim were changed. No upload occurred.

The existing controller has several distinct stages:

1. Sensor eligibility checks source snapshot age <50 ms, current IMU validity
   (including controller attitude finiteness and IMU age <50 ms), calibrated bias,
   valid finite FLOW counts, and FLOW freshness under the configured timeout.
2. Master controller priority overrides that sensor reason: disabled, disarmed,
   not ANGLE (also excludes gimbal), receiver/failsafe, low throttle, then the
   previously selected sensor reason. Throttle uses the existing isThrottleLow
   predicate; no new threshold is introduced.
3. VELOCITY_PI checks velocity.valid, height validity, configuration revision and
   velocity age, previously collapsed into velocity_invalid; then FLOW/gyro timing
   and enabled rotation validity. Diagnostics now retain the specific estimator
   reason behind velocity_invalid and distinguish revision mismatch and old velocity.
4. A separate HeightAirborneGate requires fresh valid selected activation height,
   height above deactivate, then height at/above activate for activateMs. Any invalid
   height resets this dwell, even if the estimator velocity sample remains valid.
   The ToF-selected path additionally requires the existing <150 ms ToF age before
   constructing the gate height. Once airborne, activation height hysteresis applies.
5. Roll and Pitch independently require centered sticks. PI also checks finite
   velocity/dt, dt in [5,120] ms, positive limit and at least one nonzero gain.
   A denial resets that axis on EVERY controller call, including repeated FLOW
   sequence numbers. A newly allowed inactive PI resets to zero and marks itself
   active; P/I processing waits for a subsequent distinct measurement.

The estimator has its own independent priming: after an invalid FLOW sample it
clears the velocity filters. The next acceptable sample primes them and remains
velocity-invalid; the following acceptable sample can be valid. Unreliable FLOW
also invalidates the interval boundary, so recovery can include interval reprime
before velocity priming. Thus a short interruption can extend inactivity beyond
the single failing frame. This is existing behavior, not proof of the current
flight's dominant cause. Controller activation_zero and estimator priming are
explicitly different diagnostic reasons.

MotionEstimator::tick can invalidate a previously valid velocity between FLOW
frames. Its old reason strings remain unchanged for existing consumers. A new
read-only gateReason field distinguishes height invalid, height source change,
IMU invalid, attitude/yaw, stale velocity and bias/calibration at those exact
branches. The field is never read by control logic. Invalid predict samples, configuration revision changes, bias reset/calibration
and estimator reset also retain their exact diagnostic invalidation cause. In
particular, an IMU recovery before the next FLOW frame does not erase the cause
of the still-invalid cached velocity. The onFlow estimator still
prioritizes scale, bias, FLOW timing, height, attitude/yaw, gyro coverage, rotation
configuration, rotation spike, speed outlier, then priming.

## Implementation and semantics

FlowVelocityPi records actual reset calls and reset categories. Arithmetic,
short-circuit acceptance predicate, sequence handling and reset behavior are
unchanged. FlowHold observes results AFTER its existing decisions on every
controller update, and carries the diagnostic snapshot through its existing
controller-to-serial telemetry mailbox. Blackbox reads the controller-owned copy;
CLI reads the serial cached copy. No serial printing runs in a control update.
The mode is appended after FLOW_GYRO_COVERAGE_DIAG in both enums and CLI names;
existing mode numbers and EEPROM schema remain unchanged.

controller_active means VELOCITY_PI, eligible ANGLE, and at least one PI axis
active, matching the existing combined activity interpretation. Roll/Pitch activity
and blocking reasons are independently visible. An activation frame can be active
with zero output. A pilot override on one axis does not imply both axes are inactive.

Counters are since boot and include disarmed, DIRECT and CLI time. For each reason:

- blocked_updates counts controller observations, not distinct FLOW samples.
- blocked_episodes counts entry into that selected blocking reason.
- blocked_us integrates the previously observed reason until the next controller
  observation, using modular uint32 microsecond deltas and uint64 totals.
- PI_reset_calls counts actual live-axis reset calls, summed over Roll and Pitch;
  bench/preview PI resets are excluded. Repeated denial counts repeatedly.
- active_to_inactive counts the combined active-to-inactive transition by reason.

Blocking totals use the first non-OK axis reason, Roll then Pitch. They are exclusive
primary attribution, not independent totals for every simultaneous failed flag.
They can accrue during partial-axis activity. All gate flags and both axis reasons
remain available to expose concurrent failures. Per-axis override entry counts
count false-to-true transitions, and override update counts measure each occurrence
independently. No diagnostic reset command was added.

A configuration change can cause an explicit reset followed by activation/denial
in the same update. Both are counted: config_reset flag shows the first and
reset_roll/pitch show the final reset category. Normal activation zeroing is counted
under activation_zero, never under a sensor fault. Total live reset calls can be
reconciled with the sum of reason counters. Last deactivation reason/time survive
later successful activation. Current/longest/total active times are measured at the
snapshot, not extrapolated across a stalled controller. Micros wrap is covered;
reason counters are uint32 and eventually wrap. Timing across a gap spanning an
entire micros wrap cannot be reconstructed.

The diagnostics add counters, bounded comparisons and snapshot copies; native
and firmware builds do not measure their real flight scheduling overhead. These
observations do not capture physical sensor exposure timing or all intermediate
mailbox publications. observed_flow_changes counts distinct sequences consumed
by controller observations (including the initial observation), not a hardware FIFO.

## FLOW_ACTIVE_GATE_DIAG layout

All bitfields and packed bytes must be decoded as unsigned16. One row reflects
the most recent controller update, with estimator flags from its consumed snapshot.
A logger running slower than control can miss brief transitions; cumulative CLI
counters retain those observations. Logging faster may repeat the same update.

| Channel | Value |
| --- | --- |
| debug[0] | Gate flag bits 0?15 |
| debug[1] | Gate flag bits 16?31 |
| debug[2] | Low byte Roll blocking reason, high byte Pitch blocking reason |
| debug[3] | Low byte final Roll reset reason this update, high byte Pitch reset reason; 0 means no reset |
| debug[4] | Low byte detailed estimator reason, high byte airborne gate reason (0 means airborne) |
| debug[5] | Consumed FLOW sequence modulo 65536 |
| debug[6] | Controller diagnostic update counter modulo 65536 |
| debug[7] | Current combined active duration ms, truncated and saturated at 32767 |

| Flag bit | Meaning when set |
| --- | --- |
| 0 | armed |
| 1 | angle_mode |
| 2 | rx_valid |
| 3 | no_failsafe |
| 4 | receiver_gate |
| 5 | throttle_above_minCheck |
| 6 | airborne |
| 7 | activation_dwell |
| 8 | flow_fresh |
| 9 | flow_timing_valid |
| 10 | bias_calibrated |
| 11 | imu_valid |
| 12 | height_valid |
| 13 | gyro_coverage_valid |
| 14 | rotation_valid |
| 15 | velocity_valid |
| 16 | roll_pilot_override |
| 17 | pitch_pilot_override |
| 18 | controller_active |
| 19 | PI_reset_this_update |
| 20 | roll_active |
| 21 | pitch_active |
| 22 | velocity_PI_mode |
| 23 | enabled |
| 24 | source_fresh |
| 25 | flow_measurement_valid |
| 26 | revision_matches |
| 27 | velocity_fresh |
| 28 | new_flow_frame |
| 29 | config_reset |
| 30 | attitude_finite |
| 31 | No diagnostic observation yet or controller snapshot age >=50 ms |

Flags describe actual booleans, not unconditional requirements: rotation_valid
need not pass when rotation compensation is off; dwell=1 means waiting, and
pilot_override=1 means that axis is blocked. The angle flag includes the existing
gimbal exclusion. frame velocity_valid does not include controller cache age;
source_fresh, flow_fresh, velocity_fresh and the estimator reason remain separate.
All other flags refer to the recorded update; only bit31 is evaluated at log time.

| Reason code | Name |
| --- | --- |
| 0 | none |
| 1 | disabled |
| 2 | disarmed |
| 3 | not_angle |
| 4 | receiver_failsafe |
| 5 | low_throttle |
| 6 | source_stale |
| 7 | imu_invalid |
| 8 | bias_uncalibrated |
| 9 | flow_invalid |
| 10 | flow_stale |
| 11 | height_invalid |
| 12 | gyro_coverage_invalid |
| 13 | flow_timing |
| 14 | attitude_or_yaw |
| 15 | priming |
| 16 | rotation_invalid |
| 17 | scale_unconfigured |
| 18 | rotation_spike |
| 19 | velocity_outlier |
| 20 | height_source_change |
| 21 | velocity_stale |
| 22 | revision_mismatch |
| 23 | velocity_invalid |
| 24 | below_deactivate_height |
| 25 | below_activate_height |
| 26 | activation_dwell |
| 27 | pilot_override |
| 28 | zero_gain_or_limit |
| 29 | nonfinite_PI_input |
| 30 | PI_dt_invalid |
| 31 | activation_zero |
| 32 | configuration_reset |
| 33 | not_velocity_pi |
| 34 | unknown |

The literal controller reason velocity_invalid is resolved diagnostically in
this order: revision mismatch, stale velocity, detailed estimator rejection,
height invalid, otherwise generic velocity_invalid. This detail does not change
the original controller decision. Upstream controller reasons still take priority.
The estimator reason is logged independently even when disarmed or overridden.
Unknown or legacy synthetic samples can report unknown; they are not silently
classified as a specific sensor fault.

## Read-only CLI and one short test

flow_active_gate_status requires disarmed and ARM switch off. It prints every
flag with a name, snapshot age, both axis reasons/resets, estimator and airborne
reasons, last activation/deactivation, active durations, transition counters,
per-reason blocking/reset statistics and independent pilot override counts.
All times are microseconds unless named otherwise. Snapshot age and observed
indicate unavailable/stale data. Printing does not reset any counters.

After separately installing the build, disarmed:

```text
build_info
dump
set debug_mode FLOW_ACTIVE_GATE_DIAG
save
reboot
get debug_mode
flow_active_gate_status
```

Save commits the entire current configuration. Leave gains, thresholds, scales,
rotation, bias, DIRECT/PI selection and yaw trim unchanged. Retain the baseline
status and existing Blackbox configuration. Record one short flight using the
established procedure, then land/disarm and query before reboot:

```text
flow_active_gate_status
flow_gyro_coverage_status
tof_height_diag_status
```

Preserve the Blackbox file and all status outputs. Analyze the actual armed flight
segment, not whole-log percentages. For active time compare both axes and bit18;
for a velocity_invalid episode inspect debug4, then simultaneous flags. Compare
baseline/post-flight counter deltas; CLI and startup delays contribute to totals.
Use debug5/6 to distinguish repeated logged snapshots from new observations, while
allowing modulo wrap. Repeated PI resets can greatly outnumber invalid FLOW frames.
No flight or hardware command was executed by this implementation task.

## Regression tests and verification

Seven new native tests exercise production FlowHold/PI paths: master/sensor/estimator
priority, independent overrides, height hysteresis and activation dwell, actual
estimator timing failure/reprime/recovery, exact reset-call categories including
configuration plus activation, duplicate sequence behavior, direct-mode exclusion,
wrap-safe duration accounting, latched IMU/configuration/calibration invalidations,
packed output and read-only status formatting.
Existing numerical PI, DIRECT, calibration, sensor and storage regressions also run.

| Check | Final result |
| --- | --- |
| Full native suite | 433/433 PASS, 15 groups |
| FLOW velocity group | 74/74 PASS, including seven new gate tests |
| ESP32-S3 release build | SUCCESS |
| Static RAM | 254632 / 327680 bytes (+5792 against preceding gyro diagnostics build) |
| Flash | 1121257 / 6553600 bytes (+5084) |
| Actual Xtensa Cli::execute frame | 912 / 1536 bytes, unchanged |
| FlowHold::update frame | 2400 bytes (+944) |
| FlowActiveGateDiagnostics::observe frame | 112 bytes |
| SerialManager::update frame | 1440 bytes, unchanged |
| git diff --check | PASS |
| Upload, settings save, motors | None |

Stack values are individual compiled frames, not total nested task usage or a
hardware high-water measurement. Runtime scheduling overhead remains unmeasured.
The initial checks exposed Arduino macro name collisions and an overly broad
legacy diagnostic fallback that obscured explicit priming; both were corrected.
The final complete suite and target build above use the corrected sources.

Verification logs: `.pio/flow-active-gate-tests.log`,
`.pio/flow-active-gate-build.log`. Commands:

```text
pio test -c test/all_native.ini -e native
pio run -e esp32s3
python tools/check_cli_stack.py --objdump <Xtensa objdump> --elf .pio/build/esp32s3/firmware.elf
git diff --check
```

Changed for this task: new `Control/FlowActiveGateDiagnostics.h`, diagnostic-only
fields in `Control/FlowVelocity.h` and `MotionEstimator.h`, observation/copy wiring
in `Control/FlowHold.h`, append-only debug enums/name table, Blackbox and read-only
CLI dispatch, `test/test_flow_velocity/active_gate_diag_tests.h` and its runner,
and this report. Existing unrelated working-tree changes were preserved.

The added diagnostics are verified. The dominant cause of the reported real-flight
0?4% activity remains pending a flight log with these simultaneous gate observations;
no threshold relaxation or gain change is inferred from the aggregate percentages.

## Simultaneous height investigation

FLOW_ACTIVE_HEIGHT_DIAG is an appended alternative mode for same-flight height
and controller correlation. The mode79 layout above is unchanged. See
[FLOW-ACTIVE-HEIGHT-DIAG.md](FLOW-ACTIVE-HEIGHT-DIAG.md) for packing, causal-context
flags and the additional flow_active_gate_status counters.
