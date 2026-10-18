# FLOW VELOCITY_PI validation (2026-10-15)

## Audit before modification

The existing controller is retained. SerialManager::update configures MotionEstimator,
consumes the latest IMU mailbox, selects height, calls tick, and publishes a
FlowHoldInput snapshot. FlowUart drains framed packets and invokes onFlow with the
host poll timestamp and parser reliability. Publication precedes the subsequent
serial-port drain, so a new frame reaches control on a later serial visit. The
controller reads that mailbox, FlowHold::update produces degree offsets, and
Controller::outerLoop adds them only to ANGLE roll/pitch targets before the normal
angle/rate PID and mixer. Yaw trim is downstream and is outside this task.

MotionEstimator::onFlow subtracts runtime bias (including restored saved bias).
FlowGyroWindow integrates filtered gyro rad/s over the actual previous/current
host FLOW endpoints in seconds. Causal ZOH, 192 points, <=10 ms gaps, <=5 ms tail,
<=120 ms window; physical optical exposure/latency is still unknown. No lag shift
is introduced. Parser unreliable batches/assembly reject timing and reprime.

Rotation is in raw sensor coordinates: rotX=kXR*dRoll+kXP*dPitch,
rotY=kYR*dRoll+kYP*dPitch; translation=raw-bias-rotation. Both matrix output rows
must have a nonzero coefficient when compensation is enabled. Invert acts on
sensor translation axes, then each axis uses its own radians/count scale, then
swap routes axes. With sx=(invertX?-translationX:translationX)*scaleX and the
corresponding sy: right=-(swap?sy:sx)*height/dt,
forward=-(swap?sx:sy)*height/dt, in m/s. A PT1 per output smooths accepted samples.
No additional height/dt normalization occurs before this conversion.

Height uses selectHoverHeight and MotionEstimator::selectedHeight: explicit
source policies select ToF, fused/barometric fallback or manual override.
Required ToF has no barometer fallback. ToF has its own range/status/tilt/IMU
checks and 150 ms freshness; estimator min/maxHeight and freshness also apply.
Source/policy changes reset velocity filter priming. FLOW dt is the modular
host timestamp difference; first/rejected boundaries require priming.

Estimator gates: valid settings and positive scales; calibrated bias and not
calibrating; valid fresh packet and reliable dt (5..120 ms, frame endpoint elapsed
strictly below120 ms); bounded fresh height; valid IMU, roll/pitch <=20 deg and
abs yaw rate <=0.5 rad/s; rotation readiness when enabled; abs integrated roll/
pitch <=0.35 rad; finite velocity within maxSpeed. A first accepted sample primes,
the next becomes valid. Cached accepted velocity remains between FLOW frames,
but tick invalidates at age >=120 ms and on live bias/IMU/height/attitude faults.
Controller also checks configured timeout, source heartbeat <50 ms, IMU <50 ms,
revision, timing and gyro coverage. Historical per-frame flags need not all be
cleared when the cached velocity becomes invalid; valid and reason govern use.

Audit finding: with rotation disabled, updateControlVelocity currently omits the
unconditional gyroTimingValid gate even though the PI controller requires it.
Add a failing regression then reject incomplete coverage at the estimator too.
DIRECT consumes its own raw/bias path and must remain unchanged.

PI target is zero on both axes; error=-velocity. On each new accepted sequence:
P=Kp*error; candidateI=clamp(I+Ki*error*FLOW_dt,+/-iLimit). Candidate is rejected
if P+candidate exceeds the angle limit and the I increment worsens saturation.
Otherwise I=candidate; output=clamp(P+I,+/-maxAngle). Ki=0 clears I. Duplicate
sequences hold output/I, so faster controller calls do not over-integrate. First
activation frame outputs zero. I is degrees; Kp is deg/(m/s), Ki is deg/m.
Settings currently limit each correction to **1 degree maximum**, I to1degree,
Kp to5 and Ki to2, with defaults Kp=Ki=0 and I limit0.25degree.

Positive roll banks right and positive pitch is nose-down/forward in this QUADX
path. Positive right/forward velocity therefore demands negative roll/pitch.
With the existing normal configuration swap=0,invertX=0,invertY=1, negative raw
translationX means right, positive translationY means forward. These signs assume
the stated sensor mounting; firmware tests cannot verify physical mounting.

Independent pilot deadband checks reset the corresponding live PI and leave the
other axis active. Disarm, disabled hold, non-ANGLE, receiver/failsafe, low throttle,
airborne gate, invalid/stale sensors and revision changes reset live PI. DIRECT
resets both live PI axes every call. Returning to VELOCITY_PI primes anew. Only
cached duplicate measurements hold I; output-saturation uses conditional integration,
not back-calculation and not direct downstream motor-saturation feedback.

Existing telemetry already contains velocity, P/I, unclamped/requested offsets,
Controller-recorded applied offsets and gates. Existing mailbox is reused; serial
printing stays in the CLI. Existing debug modes FLOW_HOLD, FLOW_ESTIMATOR,
FLOW_CALIBRATION and FLOW_PI expose portions of this chain. Append a separate
FLOW_VELOCITY_PI enum/name and encoder, without changing existing layouts.

## Coverage matrix at audit time

Tests below are in test_flow_velocity unless named otherwise. Existing tests
remain; only gaps are extended.

| Behavior | Existing test | Gap / planned addition |
| --- | --- | --- |
| A validity | height_sources_bounds_and_live_loss; stale_bad_dt_batch_and_outliers; uncalibrated_scales_never_create_velocity; rotation_unconfigured_or_missing_gyro_is_invalid | All valid-to-invalid transitions; exact cache timeout with fresh IMU; gyro coverage with rotation off |
| B axes | zero_velocity_and_verified_translation_signs; mapping_inversion_and_height_scaling | Complete swap/invert combination table using production estimator |
| C scaling | mapping_inversion_and_height_scaling; tof_velocity_height_scaling_and_loss | Independent unequal X/Y scales and half-dt numeric test |
| D rotation | pure_roll_pitch_matrix_compensation; rotation_plus_translation_and_switch; gyro_window_exact_partition_and_future_clip | Combined rotation with supplied K and integer count quantization |
| E bias | saved_bias_boot_precedence_and_gates (flow_hold); uncalibrated_scales_never_create_velocity | Restored positive/negative bias producing valid zero velocities |
| F stationary | zero_velocity_and_verified_translation_signs | Long jitter/noise/ToF/stored-bias sequence with justified mean bound |
| G PI signs | controller_axis_override_and_all_gates; wrong_direction_drift_gets_opposite_PI_and_preview_is_separate; real PID/mixer direction tests (flow_hold) | Covered; retain |
| H P | pi_direction_integral_and_clamps | Numeric doubling independently on both axes |
| I I buildup | pi_direction_integral_and_clamps; pi_resets_invalid_and_does_not_integrate_duplicates | Exact Ki*dt slope, zero-error hold, opposite-error unwind |
| J I limit | pi_direction_integral_and_clamps | Covered; retain |
| K output limit | pi_direction_integral_and_clamps; preview_invalid_height_velocity_stale_clamp_and_zero | Independent live axis bounds |
| L anti-windup | pi_direction_integral_and_clamps | Covered conditional rejection/unwind; retain |
| M override | controller_axis_override_and_all_gates | Covered independent axes and preview; retain |
| N reset | controller_stale_and_changed_settings_no_kick; controller_axis_override_and_all_gates; isolated_preview_PI_and_bumpless_reentry | Explicit PI/DIRECT transitions, rotation/timing/gyro/ToF faults after accumulated I |
| O DIRECT | disabled_original_pid_and_mixer_inputs; allocation/direct suites in flow_hold | Covered; full regressions required |
| Diagnostics | logging_mapping_preserves_runtime_and_reconstructs_pitch; quality_statistics_trace_encoding_and_no_mutation | New layout flags, reason packing, format completeness, clipping and nonmutation |

## Implemented gaps and narrow correction

The audit table above records the pre-change coverage. Eight production-path
tests in `test/test_flow_velocity/pi_validation_tests.h` close its gaps:

| New test | Coverage completed |
| --- | --- |
| pi_estimator_transition_matrix_and_cache_boundary | A: independent validity losses; cached ages 1, 39999, 40000, 119999 us remain valid, 120000 us invalidates |
| pi_gyro_gap_rejects_even_without_rotation | A/D: gyro gap invalidates with rotation both disabled/enabled, then normal frames recover |
| pi_all_axis_mappings_and_independent_scale_dt | B/C: all eight swap/invert combinations, both signed axes, unequal scales, double height and half dt |
| pi_current_matrix_combined_rotation_and_persisted_bias | D/E: roll, pitch and combined rotation with supplied K; restored positive/negative biases |
| pi_stationary_tof_bias_jitter_noise_sequence | F: 620 frames with stored bias, ToF and 37/43 ms jitter; 600 measured frames after settling |
| pi_numeric_p_and_i_dynamics | H/I: exact per-axis P doubling, I slope, zero-error hold and opposite-error unwind |
| pi_live_axis_limits_and_mode_fault_resets | K/N: independent live clamps, eight faults/transitions after I accumulation, bumpless restart |
| pi_debug_flags_reasons_status_and_nonmutation | New encoding, I limits, output limits, reasons, clipping, status fields and snapshot nonmutation |

The stationary test uses alternating one-count optical noise and small paired
gyro noise, scales 0.000062 rad/count and height 0.6 m. One optical count at
37 ms corresponds to about 1.01 mm/s. Each measured mean must be below 0.1 mm/s,
less than 10% of that one-count response; this is a synthetic balanced-noise
check, not a claim about real sensor noise or flight drift.

The new gyro-gap test failed before the fix (velocity remained valid with
rotation disabled). `updateControlVelocity` now rejects missing coverage with
`gyro_coverage_invalid` independently of the rotation enable switch. The existing
PI controller already rejected that condition. No PI tuning, timing shift,
DIRECT equation, yaw trim, persisted schema, bias algorithm, scale or K changed.

## Blackbox FLOW_VELOCITY_PI

The new enum/name is appended after YAW_TRIM in both firmware enum definitions.
Existing mode numbers and field layouts remain intact. Encoder reads the
controller-owned telemetry after Controller records actual applied ANGLE offsets.
There is no serial output or diagnostic feedback into control.

| Field | Meaning |
| --- | --- |
| debug[0] | Right velocity, m/s * 1000 |
| debug[1] | Forward velocity, m/s * 1000 |
| debug[2] | Zero target minus right velocity, m/s * 1000 |
| debug[3] | Zero target minus forward velocity, m/s * 1000 |
| debug[4] | Applied VELOCITY_PI roll ANGLE offset, degrees * 1000; zero in DIRECT |
| debug[5] | Applied VELOCITY_PI pitch ANGLE offset, degrees * 1000; zero in DIRECT |
| debug[6] | Two normalized I bytes when bit15 is clear; two reason bytes otherwise |
| debug[7] | Unsigned 16-bit flags below (reinterpret signed log values with & 65535) |

Targets are always zero. Error fields remain mathematical errors while disabled;
they do not imply that a PI update ran. Numeric fields saturate to int16 limits.
Applied offset is an angle target contribution, not measured attitude or motor
output. Ordinary Blackbox attitude/rate/motor fields remain available.

| Bit | Meaning when set |
| --- | --- |
| 0 | Effective cached velocity valid: frame valid, FLOW valid and fresh |
| 1 | FLOW and velocity cache within timeout; **not a new-frame pulse** |
| 2 | Frame selected height valid |
| 3 | Frame timing valid |
| 4 | Frame gyro integration coverage valid |
| 5 | Frame rotation compensation valid |
| 6 | Runtime and frame bias calibrated |
| 7 | FLOW/velocity cache stale |
| 8 | Roll stick outside deadband |
| 9 | Pitch stick outside deadband |
| 10 | Active roll request clipped at angle limit |
| 11 | Active pitch request clipped at angle limit |
| 12 | Roll I at configured nonzero I limit (PI mode) |
| 13 | Pitch I at configured nonzero I limit (PI mode) |
| 14 | PI mode, ANGLE applied, at least one axis active |
| 15 | debug[6] contains reason codes instead of I bytes |

With bit15 clear, high byte is signed int8 Roll I and low byte signed int8 Pitch I:
round(127 * I / configured I limit), clamped to [-127,127]. Decode signed byte b
as b>=128 ? b-256 : b; multiply by I_limit/127 to obtain degrees. Resolution is
I_limit/127. Save the gains/limits/configuration with each flight log. P can then
be reconstructed as Kp*error while that axis is running; CLI exposes exact P/I.

With bit15 set, high byte is estimator reason, low byte is controller reason
(first non-none Roll reason, otherwise Pitch). This applies to disabled,
starting, invalid, overridden or non-PI states. During one-axis override the
other axis may still operate, but its I magnitude is unavailable in these rows;
limit flags and applied offsets remain available. CLI reports both axis reasons
and exact I independently. No reason byte is interpreted as an I value.

Codes: 0 none; 1 disabled; 2 disarmed; 3 not_angle; 4 receiver_failsafe;
5 low_throttle; 6 source_stale; 7 imu_invalid; 8 bias_uncalibrated;
9 flow_invalid; 10 flow_stale; 11 pilot_override; 12 zero_gain_or_limit;
13 starting; 14 waiting_new_flow; 15 velocity_invalid; 16 velocity_timing_invalid;
17 rotation_invalid; 18 waiting_velocity_or_gain; 19 height_invalid;
20 below_deactivate_height; 21 below_activate_height; 22 activation_dwell;
23 not_ready; 24 stale_or_calibration; 25 height_or_imu_invalid;
26 scale_unconfigured; 27 flow_timing; 28 attitude_or_yaw;
29 rotation_unconfigured_or_timing; 30 rotation_spike; 31 velocity_outlier;
32 priming; 33 gyro_coverage_invalid; 34 not_velocity_pi; 255 unknown.
These are diagnostic codes, never control inputs. A stale cache overrides the
high-byte historical estimator reason with flow_stale. Per-frame component flags
can remain set after a live invalidation; consult bit0 and reasons together.

## Read-only CLI snapshot

`flow_velocity_pi_status` requires disarmed and ARM switch off. It reads the
existing serial-task cache of the controller mailbox; no new large stack copy,
history or blocking control-loop output is introduced. Two small telemetry fields
carry configured timeout and stick deadband. Formatting uses existing CLI scratch.

Output includes mode/enable/active; snapshot age and stale flag; right/forward
velocity, raw-domain translation and rotation counts, selected height/source,
dt, FLOW age, gyro coverage/tail, per-frame bias/scales; effective and frame
validity, individual gates, both control reasons and airborne reason; zero
targets, mathematical/processed errors, exact P/I, integrator states, unclamped,
requested and applied angles, output/I limit flags and per-axis override.
Configuration includes all PI gains/limits, deadband, timeout, scales, height
bounds, LPF/max speed and rotation enable. ToF bounds/tilt are explicitly labeled
current configuration, with its 150 ms timeout.

All runtime values describe the printed snapshot, not a fresh hardware read.
`snapshot_stale=1` means its age is >=50 ms; do not treat its active/valid bits as
live assurances. Component invalidity prints human-readable reason lines.
Physical optical exposure and hardware latency remain UNKNOWN. In DIRECT the
status explicitly labels requested/applied angles as DIRECT; it does not claim
they came from PI. A post-disarm status cannot recover in-flight I after reset;
use the Blackbox log for that history.

## Future hardware validation (not executed)

The supplied scales, K and yaw trim are context, not a calibration result of
these tests. Preserve and record the actual configuration; do not replace it
automatically. Verify the existing Blackbox device/logging setup first. This task
does not flash, arm, save settings or operate motors.

### 1. Estimator-only

With ARM off, record `dump`, `build_info`, `flow_calibration_status` and the
current scale, rotation, mapping and height settings. Verify saved/runtime bias
and the intended live ToF source. Exact first configuration commands:

```text
set flow_hold_control_mode VELOCITY_PI
set flow_hold_enable 0
set debug_mode FLOW_VELOCITY_PI
save
reboot
flow_calibration_status
flow_velocity_pi_status
```

`save` commits the entire configuration; reboot is separate. These commands do
not enable FLOW control or change gains/scales/K/yaw trim. Confirm enable=0 after
reboot. During a separately conducted manual hover, collect Blackbox data. Once
startup and height/airborne transitions settle, require valid/fresh estimator
data throughout the steady segment, no unexplained >=120 ms stale run, and no
directional velocity bias inconsistent with observed motion. Disarmed/disabled
controller reason and zero applied corrections are expected. Real zero-velocity
tolerance must be established from independently observed motion and actual noise;
the synthetic 0.1 mm/s bound is not a flight acceptance threshold.

### 2. Direction and height checks, controller disabled

Move right/left/forward/backward over textured ground at valid height while
holding attitude as steady as practical. Expected velocity signs respectively:
right +, right -, forward +, forward -. Confirm actual mounting matches the
documented mapping. Compare measured distance/time with velocity magnitude,
and check consistent height scaling. Pure tilt should not create a large
translation estimate. Fail on wrong sign, substantial unexplained scale/rotation
residual, invalid height/coverage or long stale intervals; do not proceed to
active hold until these are understood.

### 3. First active check

Only after estimator checks pass, review gains explicitly. Current defaults are
zero; this work installs no gains. Begin P-only (Ki=0) and choose low Kp from an
explicit angle budget: Kp <= permitted_initial_angle / largest_expected_speed.
For example a 0.2-degree budget at 1 m/s gives Kp<=0.2 deg/(m/s); this is a
conservative test bound, not a tuned recommendation. Keep each max correction
at or below **1.0 degree**, the existing firmware maximum (1.5 is rejected).
Confirm ANGLE, valid height/airborne gates and independent pilot override before
the active trial. Enable FLOW only as a deliberate separate hardware action.

Require opposite-drift corrections, no rapid oscillation, bounded applied angles,
independent stick takeover and immediate disarm. Stop the trial on wrong signs,
oscillation, recurring invalidity or clipping. After stable P-only behavior,
choose any nonzero Ki explicitly from I_budget/(error_bound*build_time), keeping
I_budget below the output budget and I limits within firmware limits. Verify slow
correct-sign buildup, no immediate limit hit, no growth worsening angle saturation,
and reset on override/disarm/mode loss. Synthetic tests do not validate these
hardware gains or the physical scale, latency, mounting or flight stability.

## Verification

**Software checks PASS: ready for the staged hardware validation above.** This
does not establish flight stability or validate the supplied physical calibration.

| Check | Result |
| --- | --- |
| Full native suite, 15 groups | 415/415 PASS (407 existing + 8 new) |
| FLOW velocity group | 61/61 PASS |
| FLOW hold group, including DIRECT and yaw trim regressions | 111/111 PASS |
| Other 13 native groups | 243/243 PASS |
| ESP32-S3 release build | SUCCESS |
| Static RAM | 245048 / 327680 bytes (+32 vs preceding yaw-trim build) |
| Flash | 1106493 / 6553600 bytes (+4764) |
| Actual Xtensa Cli::execute frame | 912 / 1536 bytes |
| git diff --check | PASS |
| Hardware upload / settings save / motors | None |

The pre-fix targeted run reproduced the new gyro-gap failure; its runner also
reported CTRL_BREAK at the end. The final full run completed normally with all
415 tests passing. Tests exercise production estimator/PI and encoder/formatter;
they do not replace UART CLI, Blackbox decoder, scheduling-load or flight checks
on hardware. Stack measurement is the dispatcher frame, not total nested stack.

Changed files: `MotionEstimator.h` (coverage gate), `Control/FlowHold.h` (two
telemetry configuration values), `Blackbox/FlowVelocityPiDebug.h`,
`Blackbox/Blackbox.cpp`, `Cli.h`, `ModelConfig.h` and Betaflight `platform.h`
(appended debug mode), new `pi_validation_tests.h`, its existing runner, and
this document. No EEPROM layout/version change is required.

```text
pio test -c test/all_native.ini -e native
pio run -e esp32s3
python tools/check_cli_stack.py --objdump <Xtensa objdump> --elf .pio/build/esp32s3/firmware.elf
git diff --check
```

Logs: `.pio/flow-pi-before-fix.log`, `.pio/flow-pi-tests.log`,
`.pio/flow-pi-build.log`. PlatformIO used its existing external cache with
permission; no upload command was issued.
