# FLOW translation validation and P-only activation

Automatic height and the v4 takeoff gate are now documented in [HEIGHT-ESTIMATOR.md](HEIGHT-ESTIMATOR.md); its source-selection and migration details supersede the earlier barometer-only description below.

This extends the existing velocity implementation; it does not implement position
or altitude hold. Nothing is applied, saved, or flashed by capture/analysis/preview.
No physical calibration defaults are changed. All new capture state is RAM-only.

## Commands and capture contract

```
flow_translation_capture <1..10 whole seconds>
flow_translation_capture_status
flow_translation_capture_cancel
flow_translation_analyze X|Y <signed_actual_distance_m>
flow_velocity_preview
```

Translation and rotation capture share the existing 256-element
FlowVelocitySample array (120 bytes/sample on S3, 30720 bytes total). They cannot
run concurrently with each other, hold capture or diagnostic streams. There is
no new sample buffer or heap allocation. A 1600-byte fixed TX ring buffers dump
rows; at most 64 bytes are written per service visit, bounded by transport
availableForWrite(). Capture is silent after its initial acknowledgement/header.
USB and UART use the same path. No wait/flush loop or flight-loop prints are added.

The sample rate is exactly one snapshot per new FLOW sequence, not a timer-based
10/25 Hz resampler. At 25 Hz this is about 125 frames/5 s or 250/10 s. Above 25.6 Hz
a full 10-second capture can overflow. Excess frames increment dropped; they
never overwrite earlier frames, and analysis rejects an overflowed capture.
Starting while armed/busy or outside 1..10 s is rejected. Arming aborts and discards
samples. Exit/cancel discards them. A configuration revision change aborts and
invalidates the capture; finish and analyze before changing settings.
Status state codes: 0 IDLE, 1 CAPTURING, 2 DUMPING, 3 COMPLETE, 4 CANCELLED,
5 ABORTED_ARMED. Starting a later capture replaces the previous one.

Each FLOWTRANS row prints all raw/bias/corrected, integrated gyro, rotational and
translational X/Y fields, FLOW dt, height/value/source, configured positive scales,
filtered body velocities, and velocity/FLOW/gyro/rotation/calibration flags.
Header supplies swap/invert settings. Height source: 0 INVALID, 1 OVERRIDE,
2 existing startup-relative barometer. Selection logic is unchanged.
Invalid snapshots are retained deliberately so missing validity is visible.

Summary includes sample/dropped/valid counts; requested capture duration;
translational sum, mean and RMS; velocity mean, RMS, population standard deviation,
maximum absolute value; body distances and time coverage.
For each valid velocity snapshot with finite 0 < dt <= 0.12 s:

    lateral_distance = sum(filtered_lateral_velocity[i] * dt[i])
    longitudinal_distance = sum(filtered_longitudinal_velocity[i] * dt[i])
    valid_time = sum(dt[i])

Invalid velocity frames with known usable dt contribute only to invalid_time.
Unusable/zero dt increments unknown_time_samples. uncovered_time_s is the positive
remainder of requested duration minus known valid and invalid time; it includes
missing frames/start/end gaps and is not invented zero-velocity motion.
Means/RMS are sample-weighted; distance is time-weighted. Translational statistics
include all stored snapshots, velocity statistics only valid snapshots. No samples
means zero numeric statistics with valid_velocity_samples=0, not a valid test.
The first observed frame covers its preceding FLOW interval; begin stationary and
finish stationary to avoid boundary and velocity-filter settling errors.

## Scale proposal and quality gates

X/Y name SENSOR scale parameters. With swap=0 X uses lateral distance and Y uses
longitudinal distance. With swap=1 their body-distance selection is exchanged.
Use signed distance: RIGHT/FORWARD positive, LEFT/BACKWARD negative.

    ratio = actual_signed_distance / measured_signed_distance
    proposed_scale = captured_old_scale * ratio

Scales remain positive rad/count. The helper reports old scale, actual and measured
distance, ratio, proposed scale, valid sample count/time and result. It never calls
set/save. Rejection criteria are: no completed translation capture, changed config,
any dropped samples, invalid axis; nonfinite actual or abs(actual) outside
0.05..10 m; fewer than 20 valid samples or under 0.5 s valid time; unknown dt;
invalid time over 5% of valid time or valid time under 80% of requested duration;
abs(measured) under 0.05 m; opposite measured/actual signs; invalid calibration,
height or FLOW/gyro timing on an otherwise valid frame; rotation invalid when
enabled; cross-axis net distance over 25% of selected distance; nonfinite/nonpositive
scale, scale above 0.1 rad/count, or ratio outside 0.25..4.
These are diagnostic plausibility thresholds, not proof of accurate height or pure
translation. Out-and-back near-zero net displacement is rejected. Use separate
one-way captures; automatic motion segmentation/refitting is intentionally absent.

## Stationary noise procedure (props removed)

Keep disarmed and level over texture. Measure camera-to-floor distance. For a
measured 0.20 m setup only:

```
set flow_hold_enable 0
set flow_height_override_m 0.20
flow_calibration_status
flow_velocity_debug
flow_translation_capture 5
```

Use your already verified physical scales/matrix and enabled rotational
compensation; do not overwrite them from this guide. Confirm calibration, timing,
rotation, height and velocity validity before capture. Remain stationary throughout.
Send back the header, all rows, summary, flow_calibration_status and
flow_velocity_debug, plus actual height and surface description. Compare mean,
RMS, stddev and maximum velocity on each axis; noise does not automatically tune P.

## Known-distance procedure (props removed)

Keep enable=0 and the measured height override. Start each capture stationary,
translate smoothly during the middle of the window, then stop and hold until it
finishes. Constant speed is not required. Do not return during the same capture.
Wait for the dump to finish, then analyze before starting another capture.

RIGHT exactly 0.50 m:
```
flow_translation_capture 5
flow_translation_analyze X 0.50
```
LEFT exactly 0.50 m, a separate capture:
```
flow_translation_capture 5
flow_translation_analyze X -0.50
```
FORWARD exactly 0.50 m:
```
flow_translation_capture 5
flow_translation_analyze Y 0.50
```
BACKWARD exactly 0.50 m:
```
flow_translation_capture 5
flow_translation_analyze Y -0.50
```

Expected body distances are respectively +0.50 lateral, -0.50 lateral,
+0.50 longitudinal, -0.50 longitudinal. Compare forward/reverse proposals and
repeat; disagreement calls for checking height, tilt, rotation residuals, surface,
zero calibration and filter settling. Apply a reviewed positive scale explicitly
with set flow_scale_x/value or flow_scale_y/value, then repeat independent tests.
Use normal save only after accepting the results. Never repair signs with negative
scales. Calibration bias is runtime-only and startup recalibrates after reboot.

## PI equations, signs, gates and preview

The inner ANGLE/rate PID and mixer are untouched. Existing QUADX Mixers.h rows
are roll [-100,-100,+100,+100], pitch [+100,-100,+100,-100] for RR,FR,RL,FL.
Positive roll increases left thrust -> right bank. Positive pitch increases rear
thrust -> nose down. Controller.cpp adds FLOW degree offsets to the existing ANGLE
setpoints with positive sign. Therefore right drift requires negative roll;
forward drift requires negative pitch (nose up/backward acceleration). Opposite
motions reverse these signs. The verified sensor mapping/rotation equations remain
unchanged, and scales multiply counts only after rotational subtraction.

Each live axis on each NEW accepted FLOW sequence:

    target = 0 m/s
    error = target - measured_filtered_velocity
    P = Kp * error
    I_candidate = clamp(I + Ki * error * dt, -I_limit, +I_limit)
    accept candidate unless it increases saturation in that direction
    correction = clamp(P + I, -max_angle, +max_angle)

Kp: degrees/(m/s). Ki: degrees/metre. P, I, limits and output: degrees.
The settings validator limits roll/pitch maximum corrections to 0..1 degree.
Anti-windup permits unwinding; it rejects integration further into saturation.
Invalid/override/config changes clear integral/output. Ki=0 explicitly clears any
previous integral contribution. No integral kick is retained across pilot override.
No AIRMODE requirement is introduced.

Live PI requires enable=1, mode VELOCITY_PI, armed, ANGLE and non-gimbal,
valid RX channels with no RX loss/failsafe and idle failsafe phase, throttle above
existing low-throttle threshold, finite/fresh attitude/IMU (<50 ms), fresh producer
snapshot (<50 ms), calibrated finite valid FLOW, FLOW age below configured timeout,
valid velocity/height and matching config revision, fresh velocity timestamp,
FLOW timing and gyro timing valid, and valid compensation when enabled.
Estimator validity additionally enforces scales, height range/freshness, FLOW dt,
tilt <=20 degrees, yaw rate <=0.5 rad/s, angular increments <=0.35 rad, speed limit,
and initial filter priming. Each axis independently requires its centered stick.
Invalid gates reset live PI immediately; changing settings resets both axes.

Preview is deliberately P-only and uses separate diagnostic values, never live
integral or returned control offsets. Select VELOCITY_PI while leaving enable=0.
It requires disarmed, fresh valid calibrated velocity/height/timing and centered
stick per axis. It reports errors, P, I=0, clamped corrections, limited/active flags
and reasons. It does not require arm/enable/throttle to preview.

```
set flow_hold_enable 0
set flow_hold_control_mode VELOCITY_PI
set flow_vel_ki_x 0
set flow_vel_ki_y 0
set flow_vel_kp_x 0.2
set flow_vel_kp_y 0.2
set flow_vel_max_roll_deg 1
set flow_vel_max_pitch_deg 1
flow_velocity_preview
```

While an assistant reads snapshots, move right/left/forward/backward individually.
Right -> negative roll, left -> positive roll, forward -> negative pitch,
backward -> positive pitch. Existing flow_hold_capture 3 also records preview
roll/pitch over motion; flow_velocity_preview provides the detailed snapshot.
Preview does not alter desiredAngle, desiredRate, PID or motors.

## Logging and first P-only flight

Kp defaults remain zero. A deliberately small bench/initial trial range is
0.1..0.3 degrees/(m/s); 0.2 commands only 0.1 degree at 0.5 m/s. This is a bounded
starting experiment, not an aircraft stability guarantee; noise/response must be
measured. Keep Ki=0 until P-only behavior is verified. Only then increase Ki
slowly to address persistent residual drift. This does not hold XY position.

After validating scales and directions, the user may explicitly configure:
```
set flow_hold_enable 1
set flow_hold_control_mode VELOCITY_PI
set flow_vel_kp_x 0.2
set flow_vel_kp_y 0.2
set flow_vel_ki_x 0
set flow_vel_ki_y 0
set flow_vel_max_roll_deg 1
set flow_vel_max_pitch_deg 1
set flow_rot_comp_enable 1
set flow_height_override_m 0
set debug_mode FLOW_PITCH
set blackbox_rate 3
set blackbox_mask 0
save
```

These are instructions, not commands applied by the implementation. Retain your
measured scales/matrix and established UART recorder configuration. Do not change
receiver/motor resources. The existing height source is startup-relative barometer,
not terrain ranging. With override=0 it must actually be valid and appropriate for
camera-to-surface height; near-zero ground height is invalid by design. A fixed
0.20 m override is only meaningful if the camera is intentionally kept near that
measured height. No altitude is invented and no altitude hold is added.
After reboot wait for startup calibration, then verify calibration/FLOW/gyro/
rotation/height/velocity flags. Do not interpret valid barometer data as proof of
correct terrain distance. Use the existing ANGLE flight state, with a verified
manual recovery/disarm path. Do not require AIRMODE.

Record the existing nonblocking hardware UART binary Blackbox log, using the
already configured exclusive recorder port and tools/capture_blackbox.py. Check
flow_log_status before/after: ready, debug fields enabled, rate, dropped bytes=0.
Native USB CLI diagnostics are not the flight recorder. Do not select synchronous
internal flash logging as a new timing solution. Exact setup and decode mapping
are in FLOW-VELOCITY-HOLD.md sections 8/9.

No new flight-loop logger is needed: existing FLOW_PITCH (63) debug channels are
raw Y, bias Y, rotation Y, longitudinal mm/s, correction millidegrees, base pitch
centidegrees, measured pitch centidegrees, packed flags/age. Reconstruct corrected
as raw-bias, translation as corrected-rotation, target=0, error=-velocity,
P=Kp*error while active, I=0 for P-only, final pitch=base+correction. Standard fields
supply timestamp, desired rates, gyro, PID terms, throttle and motor[0..3].
FLOW_LATERAL (64) provides the same roll chain. FLOW_PI (65) records both axes P/I
and actual PID outputs. FLOW_HEIGHT (66) adds height/source, dt, raw velocities and
gyro timing; FLOW_ROTATION (67) provides raw/corrected and integrated angles.
Eight debug channels cannot record every requested field simultaneously; this
retains the permitted pitch-first tradeoff with separate height/PI/lateral runs.
Flags low bits: FLOW, calibrated, velocity, rotation, height, active, saturated,
pilot override; high byte: age ms saturated at 255. Signed int16 display must be
interpreted as an unsigned word. All channels retain existing quantization/clamps.

Logging rate is existing loopRate/2^blackbox_rate for rate=1..4; at 1000 Hz/rate=3,
125 Hz, with repeated FLOW values between frames. Eight int16 debug values are
about 2 KB/s uncompressed at 125 Hz, plus standard fields/headers. Existing
4 KB serial queue/64-byte drain and drop counter are unchanged. Capture adds one
120-byte copy per frame; summaries run only after sampling. CPU/USB-driver latency
and actual log capacity still require hardware measurement; no timing guarantee
is inferred from host tests.

Abort the experiment and recover/disarm safely on wrong correction sign,
increasing oscillation, accelerating drift, invalid/stale estimator, unexpected
attitude request, or abnormal motor/output. The objective is reduced drift without
oscillation, not perfect position hold. Do not tune I before P is demonstrated.

## Persistence and unchanged behavior

No persistent fields were added: config version 3 and S3 ModelConfig size 1232
bytes remain unchanged; v1/v2 migration and v3 validation are untouched. Buffers,
statistics, distances, proposals, bias/validity and PI integral remain runtime-only.
Motor mapping remains M1 GPIO12 RR, M2 GPIO13 FR, M3 GPIO21 RL, M4 GPIO14 FL as
configured by the user. Target defaults, mixer, RX and inner PID are not edited.
DIRECT, startup calibration, height choice and rotation compensation are retained.

Changed files for this task:
- lib/Espfc/src/FlowRotationCapture.h: shared translation mode/statistics/analysis.
- lib/Espfc/src/Cli.h: commands, preview and bounded capture dump queue.
- lib/Espfc/src/Control/FlowHold.h: explicit timing/rotation gates, preview override.
- lib/Espfc/src/Control/FlowVelocity.h: explicit zero-Ki integral clearing.
- test/test_flow_velocity/test_flow_velocity.cpp: new diagnostic/PI regression cases.
- docs/FLOW-TRANSLATION-VALIDATION.md: this operating guide/report.

## Verification results

- `pio test -c test/imu.ini -e native`: 170/170 passed in eight suites.
  Six added test cases cover summary integration/signs/noise, scale proposals and
  rejections, bounds/overflow/cancel/config changes/clock wrap, and preview gates,
  signs, clamps, P-only integral clearing and zero returned disarmed offsets.
  Existing FLOW HOLD, startup calibration, rotation, estimator, configuration
  migration, logging/TX backpressure, real-controller/mixer regression, UART,
  IMU/barometer and IR cases passed. Fixed array storage and absence of allocation
  in capture/observe were also inspected; there is no heap allocation probe.
- `pio run -e esp32s3`: SUCCESS. Flash 988377 / 6553600 bytes (15.1%);
  static RAM 131688 / 327680 bytes (40.2%). No upload/flash command was run.
- Logs: `.pio/flow-translation-tests.log`, `.pio/flow-translation-build.log`.
- `git diff --check` reported no whitespace errors (existing CRLF warnings only).
- Hardware/transport timing and physical drift response remain bench/flight
  verification tasks; passing synthetic tests is not a claim of flight validation.
