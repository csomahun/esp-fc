# Relative height for FLOW velocity hold

> **Observer update:** Sections describing the original calibration and observer below are historical. Use [HEIGHT-OBSERVER-FIX.md](HEIGHT-OBSERVER-FIX.md) for the observer equations and hardware procedure; [HEIGHT-GROUND-CALIBRATION.md](HEIGHT-GROUND-CALIBRATION.md) contains the latest acquisition limits, sliding behavior, diagnostics, and validation.

Implementation report and operating guide. No firmware was flashed and no live
settings, FLOW scales, rotation coefficients or PI gains were applied by this task.
This is relative height estimation and a VELOCITY_PI eligibility gate, not altitude
hold: it never commands throttle and never independently generates attitude offsets.

## 1. Existing barometer audit

`Device/BaroBMP085.h` reads the pressure ADC and factory coefficients, compensates
using the temperature-derived fine value, and returns compensated pressure in Pa.
Temperature is already compensated in degrees C. It selects OSS=3, Ultra High
Resolution. Conversion deadlines are 4550 us temperature and 25550 us pressure.
`Sensor/BaroSensor.h` alternates these states without waiting: ~33.2 Hz theoretical
conversion limit, roughly 30 Hz with scheduler/I2C overhead. At an 800 Hz visit
rate the rounded waits alone are approximately 5 + 26.25 ms (~32 Hz); actual rate
must be read from `stats`. Its successful-pressure counter reports the measured
rate. No new sensor driver, compensation, conversion mode or gyro rate is added.
The driver's existing 10 ms reset delay occurs only at device initialization.
Short synchronous I2C register transactions remain; conversion waits are nonblocking.

The existing MSP altitude path uses pressure PT1, pressure-to-altitude conversion,
the configured altitude filter, and a startup-only altitude bias in metres. That
path and its existing filter settings are preserved. The new estimator receives
unfiltered *compensated* pressure through a bounded mailbox before those filters.
`raw_pressure_pa` means compensated pressure before filtering, not ADC counts.
Existing BMP debug still exposes ADC values if needed.

## 2. Reference and ground calibration

Automatic startup calibration collects a contiguous >=1.8 second window with at
least 40 and at most 64 valid samples while disarmed and stationary. At ~30 Hz
this is about 55 samples. IMU freshness <50 ms, gyro absolute rates <0.15 rad/s,
and acceleration magnitude within 0.35 m/s2 of 9.80665 are required. Motion resets
the window; invalid pressure and barometer gaps >150 ms restart it. Pressure must
be finite, 30000..120000 Pa, with reception age <=150 ms.

The window must have pressure population stddev <=6 Pa and a difference <=2 Pa
between first/last quarter means. Rejected windows retry automatically. The
baseline is a 20%-trimmed pressure mean: sort the fixed array and discard floor(N/5)
values at each end. Mean/stddev/count are exposed during collection. The baseline
altitude is zero by definition; no sea-level pressure constant is used.

A successful baseline freezes, including during disarmed elevated bench holds.
Arming cannot calibrate. On an armed -> disarmed transition, velocity, filters and
validity reset, and a new stationary ground window is allowed. This assumes normal
landing onto the reference surface before disarm; disarming while carried elsewhere
will establish a new reference there. `height_calibrate_ground` explicitly restarts
while disarmed and is rejected while armed or a capture is busy. Baseline and all
bias/filter states are runtime-only and never saved.

Relative vertical displacement is not camera-to-floor distance. Set
`height_camera_ground_offset_m` to the measured camera clearance at the normal
resting position if nonzero. FLOW automatic scaling uses fused displacement plus
this offset. The takeoff gate uses displacement alone: neither this geometric
offset nor a FLOW height override proves takeoff. Uneven terrain/changed floor
height cannot be measured with the available sensors.

## 3. Pressure filtering, outliers and noise

For local baseline P0 and compensated pressure P in Pa:

    h_raw = 44330 * (1 - (P/P0)^0.19029495) metres

The ratio/power calculation uses double intermediates before storing float
metres. Decreasing pressure is positive upward displacement. Raw displacement
must be finite and within +/-100 m; accepted intervals must be >=5 ms.

Outlier gate: reject a sample when

    abs(h_raw - last_filtered_height) > height_baro_outlier_m + 5 * min(dt_baro, 0.2)

The fixed 5 m/s allowance avoids rejecting normal rapid movement. A large coherent
change can reacquire after three successive candidates within half the outlier
threshold of each other. Therefore actual sustained motion is not rejected forever.
Single spikes do not enter the median. Rejections increment baro_outlier_count and
do not refresh the last accepted timestamp. The reference is filtered height,
not the previous raw sample, avoiding asymmetric rejection of alternating noise.

Accepted raw heights pass through a fixed median-of-5 (available-sample median
during priming), then PT1 with actual accepted barometer dt:

    tau_b = 1/(2*pi*height_baro_lpf_hz)
    alpha_b = dt_b/(tau_b + dt_b)
    filtered += alpha_b * (median - filtered)

Default 1.5 Hz, tau about 106 ms; allowed 0.5..5 Hz. No heap allocation is used.
A fixed rolling 32-sample window (~1.1 s at 30 Hz) computes raw height mean,
population variance/stddev and innovation RMS. Rejected samples are represented
by the outlier counter rather than entering that window. Real vertical movement
also contributes to this noise estimate; it is not exclusively sensor noise.

## 4. Acceleration and fusion

Use the existing aligned accelerometer in m/s2 and existing `angleQ` attitude.
`SensorManager::publishMotionImu()` already publishes these coherently for supported
Mahony/Madgwick fusion. No second attitude solution or direct magnetometer height
input is added. The existing quaternion convention rotates body vectors to world:

    a_world = q * (0, a_body) * conjugate(q)
    a_vertical_raw = a_world.z - 9.80665

World vertical acceleration/velocity/height are positive UP. Tests cover roll and
pitch tilts, stationary gravity removal and both acceleration signs. Quaternion
norm must be within 0.05 of unity; vector/gyro values finite; IMU dt in (0,50] ms;
age <50 ms; absolute raw vertical acceleration <=40 m/s2. Invalid input is excluded.

Acceleration bias is the mean vertical acceleration during the disarmed stationary
ground-calibration window (after the first valid pressure sample, at most 2000 IMU samples). It freezes on success and throughout flight; it does
not adapt during later hand movements. An 8 Hz PT1 (tau ~19.9 ms; configurable
2..20 Hz) filters raw vertical acceleration minus that bias using actual IMU dt.

Prediction on each NEW IMU sample, only with a baseline and bounded barometer age:

    h_pred = h + v*dt_i + 0.5*a_filtered*dt_i^2
    v_pred = v + a_filtered*dt_i

With the current ~400 Hz accelerometer, prediction follows those new samples,
not duplicate 800 Hz gyro/control visits. At an accepted pressure update:

    innovation = baro_filtered - h_pred
    e = clamp(innovation, -height_baro_outlier_m, +height_baro_outlier_m)
    Kh = 1 - exp(-height_fusion_pos_gain * trust * dt_b)
    Kv = height_fusion_vel_gain * trust^2 * dt_b
    h = h_pred + Kh*e
    v = v_pred + Kv*e

Position gain defaults to 2 /s and velocity gain to 1 /s2. At trust=1 this is the
continuous-time critically damped observer reference (natural frequency ~1 rad/s),
with discrete, actual-dt corrections. Kh at 30 Hz is ~0.0645; Kv ~0.0333 /s.

    quality = max(raw_height_stddev, abs(innovation))
    trust_target = clamp(noise_threshold / max(quality,0.001), 0.15, 1)

Trust moves toward target with a 1 Hz PT1, dt capped at 0.2 s. Noise threshold is
0.15 m by default. Squaring trust in Kv preserves the reference damping ratio when
measurement trust decreases. Barometer correction never intentionally goes to zero;
no hard trust switch or throttle-to-pressure formula is used. High noise slows
long-term correction, while acceleration still supplies transient prediction.
Propeller pressure bias remains unobservable as true height: these filters cannot
prove that a sustained pressure change is flight. Physical barometer foam/wind
shielding may improve results. No +/-5 cm or +/-10 cm performance is claimed yet.
At 100000 Pa, the equation gives about 8.4 cm/Pa; the existing BMP driver returns
integer-Pa compensated measurements. Filtering can improve the stable mean but
cannot remove environmental drift or systematic rotor-wash bias.

## 5. Validity, loss and source selection

Baro valid means a valid baseline and an accepted pressure sample under 150 ms old.
Fused estimate validity requires valid settings, baseline, an accepted sample,
finite |h|<=100 m and |v|<=20 m/s, barometer age below the configured timeout, and
valid IMU OR fresh barometer. Invalid states stop velocity integration and reset v;
nonfinite states are sanitized and require barometric re-anchoring.

- IMU/attitude temporarily invalid but baro fresh: output filtered barometric height,
  vertical velocity=0, source FILTERED_BARO_FALLBACK. Normal FLOW IMU/controller
  gates still apply; this fallback does not bypass them.
- Barometer under 150 ms: normal correction. Between 150 ms and timeout: bounded
  inertial prediction with valid IMU, reason bounded_inertial.
- Default timeout 500 ms (configurable 200..1000): height becomes invalid, PI stops.
  There is no unbounded inertial-only integration. On reacquisition after that
  timeout the estimate reanchors to median barometric height with zero velocity.

FLOW source priority:
1. Positive `flow_height_override_m`: OVERRIDE for scaling only.
2. Zero override and valid automatic estimate: FUSED_BARO_IMU or
   FILTERED_BARO_FALLBACK, plus the measured resting camera offset.
3. Otherwise INVALID. No clamp to a fake minimum height.

Existing `flow_min_height` / `flow_max_height` are reused instead of redundant new
names: safe defaults 0.10..3 m. User-saved limits migrate unchanged. These bounds
apply to camera height used by FLOW, including an override. Debug reports automatic
height/source separately from `flow_height_used_m` and `flow_height_source`.

## 6. VELOCITY_PI takeoff/landing gate

The controller task receives height in the same coherent mailbox as FLOW. The
height gate is independent of master enable, so it can be diagnosed with
flow_hold_enable=0. It does not bypass any existing live PI conditions.

- Disarmed: gate off, activation timer reset.
- Invalid/nonfinite height or height snapshot age >=50 ms: gate off/reset.
- Rise above startup resting position <=0.08 m: gate off/reset.
- Inactive and height <0.12 m: stay off, reset dwell.
- Height >=0.12 m continuously for 350 ms: gate on.
- Already active: stay on through the 0.08..0.12 m hysteresis band.
- Landing <=0.08 m, invalidity or disarm: off immediately.

Thresholds and dwell are configurable. The physical gate uses no FLOW override or
camera offset. An overridden 0.20 m FLOW height cannot activate PI on the ground.
Live correction still requires enable=1, VELOCITY_PI, armed, ANGLE-compatible state,
receiver valid/no failsafe, existing non-low-throttle gate, calibrated/fresh FLOW,
valid FLOW and gyro timing, compensation valid if enabled, valid height/velocity,
matching config revision, fresh producer/IMU state, and centered stick per axis.
When the physical gate or normal gates fail, both PI outputs/integrators reset;
pilot override retains the existing per-axis reset. No AIRMODE requirement is added.
The disarmed P-only preview intentionally does not require the airborne gate.
DIRECT behavior and its existing gates are unchanged.

## 7. Persistent settings and migration

| Setting | Default | Range/units |
|---|---:|---|
| height_baro_lpf_hz | 1.5 | 0.5..5 Hz |
| height_accel_lpf_hz | 8 | 2..20 Hz |
| height_fusion_pos_gain | 2 | 0.2..5 /s |
| height_fusion_vel_gain | 1 | 0.05..4 /s2 |
| height_baro_outlier_m | 0.75 | 0.2..3 m |
| height_baro_noise_threshold_m | 0.15 | 0.03..1 m |
| height_camera_ground_offset_m | 0 | 0..0.5 m, measured resting camera clearance |
| height_baro_timeout_ms | 500 | integer 200..1000 ms |
| flow_hold_activate_height_m | 0.12 | 0.08..1 m above resting reference |
| flow_hold_deactivate_height_m | 0.08 | 0..activate-0.02 m |
| flow_hold_activate_delay_ms | 350 | integer 250..2000 ms |

Normal CLI set validation, preSave/postLoad and EEPROM backend are reused.
Version 4 appends 44 bytes, increasing S3 ModelConfig from 1232 to 1276 bytes;
header remains 4 bytes and EEPROM reservation remains 2048. Versions 1/2/3 accept
only their exact target-specific prefix sizes and default the appended block.
Version-3 user scales, matrix, gains, mapping, receiver and motor settings are
preserved byte-for-byte. Load does not automatically rewrite EEPROM. Unknown
versions/sizes remain rejected. Invalid new settings reset the new block and disable
FLOW HOLD. No runtime height, velocity, bias, baseline, histories, gate, capture
samples or validity flags are stored. Fresh FLOW HOLD still defaults disabled.

## 8. CLI, capture and logging

```
height_calibrate_ground
height_debug
flow_height_debug
height_capture <1..10 whole seconds>
flow_height_capture <1..10 whole seconds>
height_capture_status
height_capture_cancel
```

Both debug names are aliases. They report pressure/temperature, all barometric
stages, mean/stddev/innovation RMS/trust, outliers/age, body acceleration, raw/filtered/
bias vertical acceleration, h/v, validity/source/reason, ground statistics/result,
airborne reason, scaling height/source and actual FLOW HOLD activity.

Capture is disarmed-only, mutually exclusive with existing captures/streams,
10 Hz, fixed 100 snapshots (36 bytes each on S3), maximum 10 s. Late service slots
increment dropped instead of generating synthetic catch-up samples. Each snapshot
records timestamp, pressure, barometric stages, vertical acceleration, fused h/v
and validity flags. Capturing is silent; rows and summary drain after completion
using the existing 1600-byte TX queue with <=64 bytes per available-capacity visit.
Arming aborts/discards; exit/cancel clears it. USB/UART use the same path.
Summary reports total/dropped/valid counts, valid height mean/population stddev/
min/max/peak-to-peak, valid barometer mean/stddev and valid vertical velocity
mean/stddev. Zero valid count means no usable measurement, not a successful zero.

New appended debug mode `HEIGHT_ESTIMATOR` (ID 68) uses existing Blackbox framing:

| Channel | Meaning |
|---|---|
| 0 | raw relative barometric height, mm |
| 1 | filtered barometric height, mm |
| 2 | fused relative height, mm |
| 3 | vertical velocity, mm/s |
| 4 | filtered bias-corrected vertical acceleration, mm/s2 |
| 5 | source bits 0..1; height valid bit2; baro valid bit3; airborne bit4; armed bit5 |
| 6 | longitudinal velocity, mm/s |
| 7 | pitch correction, millidegrees |

Standard Blackbox includes time, throttle, desired rates, gyro/PID and M1..M4.
Existing FLOW_PITCH/FLOW_LATERAL modes supply raw FLOW, bias, rotational correction,
velocity and attitude chain; FLOW_PI supplies both PI terms. Eight channels do not
contain every field simultaneously: use separate height and horizontal diagnostic
runs. Existing serial logging queue/backpressure and all old mode IDs are preserved.
At an 800 Hz loop and blackbox_rate=3, log rate is about 100 Hz; eight int16 debug
fields cost up to ~1.6 KB/s uncompressed before normal fields/headers. Confirm
flow_log_status rate/ready/drops on hardware; an exclusive hardware UART recorder
is the existing nonblocking flight logger. No new flight-loop serial printing or
synchronous flash logger is introduced.

## 9. Bench and flight procedures

A. Ground baseline, props removed, disarmed, normal resting surface:

```
set flow_hold_enable 0
set flow_height_override_m 0
height_calibrate_ground
height_debug
```

Remain stationary at least 2 seconds, then repeat height_debug. Expect result=success,
ground_baseline_valid=1, height_estimator_valid=1, estimated_height near zero,
vertical velocity near zero, airborne_gate_active=0. During collection expect sample
count/mean/stddev and collecting/waiting/retry reason. If the camera rests 0.05 m
above the floor *as measured*, use `set height_camera_ground_offset_m 0.05`.
Otherwise set the measured value; do not copy an assumed clearance. Use `save` only
when accepting tuning; it reboots/requires a new stationary startup calibration.

B. Stationary levels, same floor, props removed:

After one ground calibration, test resting, +0.10, +0.20, +0.30, +0.50 m vertical
rise relative to resting position. If specifying absolute camera-floor heights,
subtract the resting camera clearance to obtain expected relative estimator h.
Do NOT run ground calibration at the elevated positions. At each level settle,
then remain still throughout:

```
height_debug
height_capture 5
```

Return the full rows/summary and debug, known rise/camera height, pressure stddev,
noise/innovation/trust, valid counts and drops. Compare mean error, height stddev
and peak-to-peak. Requested +/-5 cm (excellent) or +/-10 cm (acceptable) are hardware
acceptance targets, not guarantees. If errors approach the 8/12 cm gate thresholds,
do not enable live hold based on those thresholds.

C. Vertical step, props removed:

```
height_capture 10
```

Begin holding at +0.20 m, smoothly rise to +0.50 m, hold, then return to +0.20 m
and hold. Do not recalibrate. Return rows as well as summary: settling time and
overshoot require the time series. Compare fused/filtered heights, acceleration
and velocity, and note the physical movement times. This checks dynamics that
five-second stationary summaries cannot establish.

D. FLOW automatic height, props removed:

```
set flow_hold_enable 0
set flow_height_override_m 0
height_debug
flow_velocity_debug
```

At a measured height within configured FLOW limits expect automatic
height_source=FUSED_BARO_IMU, flow_height_source=FUSED_BARO_IMU,
height_estimator_valid=1, height_valid=1 and velocity_valid=1 after priming.
On the resting surface velocity_valid may correctly remain zero due to minimum
height. No invented minimum is inserted. Existing translation capture/analyze
and velocity preview remain available; preserve your measured FLOW scales/matrix.

E. Takeoff-gate-only test:

Keep flow_hold_enable=0. Disarmed hand lifting must never activate the gate.
For an armed test use the normal RC arming path with props removed and the existing
external Blackbox recorder; CLI normally inhibits arming and is not bypassed.
Prepare `set debug_mode HEIGHT_ESTIMATOR`, `set blackbox_rate 3`,
`set blackbox_mask 0`, and `save`, retaining the established UART recorder setup.
After reboot ground calibration, arm normally at rest: airborne bit must remain 0.
Raise smoothly above +0.12 m and hold >350 ms: physical gate may become eligible,
but live FLOW correction stays zero because enable=0. Lower through +0.08 m: off.
Disarm resets the gate and starts a new ground window. Inspect the log; a post-disarm
CLI snapshot cannot show the preceding armed state. Stop if ground pressure noise
or prop wash creates false airborne eligibility.

F. First P-only velocity-hold flight, only after A-E pass:

The following are instructions for explicit user application, not settings applied
by this implementation. Preserve measured camera offset, physical FLOW scales and
rotation matrix. Confirm the existing source is a usable floor-relative proxy.

```
set flow_height_override_m 0
set flow_hold_control_mode VELOCITY_PI
set flow_hold_enable 1
set flow_rot_comp_enable 1
set flow_vel_kp_x 0.5
set flow_vel_kp_y 0.5
set flow_vel_ki_x 0
set flow_vel_ki_y 0
set flow_vel_max_roll_deg 1
set flow_vel_max_pitch_deg 1
set flow_hold_activate_height_m 0.12
set flow_hold_deactivate_height_m 0.08
set flow_hold_activate_delay_ms 350
set debug_mode HEIGHT_ESTIMATOR
set blackbox_rate 3
set blackbox_mask 0
save
```

Wait stationary through startup calibration. Verify valid ground/FLOW calibration,
pressure/IMU/gyro timing, rotation compensation, scaling height and velocity before
testing at flight height. Take off with normal pilot throttle: no horizontal PI
correction on the ground; correction becomes eligible after measured rise/dwell.
No AIRMODE or automatic throttle is required. Record height-mode Blackbox first,
then a FLOW_PITCH run if stable to examine the horizontal chain. Monitor drops.
The objective is reduced drift without oscillation, not XY position or altitude hold.
Keep I zero; do not tune it automatically.

Abort and recover/disarm safely on severe height jumps, repeated invalid height,
ground activation, wrong correction sign, fast oscillation/accelerating drift,
unexpected roll/pitch or abnormal motors/outputs. Software cannot distinguish
sustained barometric pressure bias from true altitude without another reference.
Do not treat an enabled gate or passing unit test as proof of actual flight safety.

## 10. Files and timing

Added: HeightSettings.h, HeightEstimator.h, HeightCapture.h,
test/test_height_estimator/test_height_estimator.cpp and this guide.
Modified under lib/Espfc/src: Sensor/BaroSensor.h (publish pressure only), Model.h,
ModelConfig.h, Storage.h, SerialManager.cpp, MotionEstimator.h,
Control/FlowHold.h, Control/FlowVelocity.h, Cli.h, Blackbox/FlowLog.h,
Blackbox/Blackbox.cpp. Also lib/betaflight/src/platform.h (appended debug enum),
test/imu.ini, FLOW hold/velocity/motion estimator tests (v4/source/gate fixtures),
and links in FLOW operating guides.

Driver compensation/OSS, MSP barometric altitude, gyro/control scheduling, target
pins, motor mapping (GPIO12 RR, GPIO13 FR, GPIO21 RL, GPIO14 FL), QUADX mixer,
receiver, inner ANGLE/rate PID, FLOW mapping/signs, scales, matrix, zero calibration,
DIRECT equations and PI signs are unchanged. Capture/analyze/preview regression
coverage is retained. No firmware was flashed.

Work is bounded: one pressure mailbox copy per conversion; one quaternion rotation
and prediction per new IMU sample; five-element median, pow, 32-element statistics
and correction per accepted barometer frame; gate checks at controller rate;
10 Hz capture copies. No heap allocation in these paths. New median/statistics are
not computed at 800 Hz. Actual CPU utilization, loop jitter and barometer rate must
be measured with `stats` on the aircraft; no hardware timing was measured here.

## 11. Final verification

- `pio test -c test/imu.ini -e native`: **188/188 passed**, nine suites, including
  18 new height/baseline/fusion/capture/source/gate/migration/logging cases and all
  previously focused FLOW/rotation/translation/PI/sensor/IR regressions.
- `pio run -e esp32s3`: **SUCCESS**. Flash **1006337 / 6553600 bytes (15.4%)**;
  static RAM **137296 / 327680 bytes (41.9%)**. The final build log contains no
  compiler warnings. Relative to the preceding translation build: +17960 flash,
  +5608 static RAM bytes.
- ELF type inspection confirms ModelConfig **1276 bytes**, HeightSettings
  **44 bytes** on ESP32-S3. The v3 prefix remains **1232 bytes**.
- `git diff --check`: no whitespace errors; existing CRLF conversion warnings only.
- Logs: `.pio/height-tests.log`, `.pio/height-build.log`.
- Artifact: `.pio/build/esp32s3/firmware.bin`. **Nothing was flashed.**
- Physical accuracy, rotor-wash behavior, actual rate and CPU/jitter are unmeasured;
  the bench procedures above are required before claiming hardware performance.
