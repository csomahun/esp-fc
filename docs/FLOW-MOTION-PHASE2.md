# Phase 2: diagnostic horizontal motion

Historical diagnostic-phase document. The current estimator/control extension is documented in [FLOW-VELOCITY-HOLD.md](FLOW-VELOCITY-HOLD.md). Its verified raw signs are +X=LEFT and +Y=FORWARD; the provisional opposite signs below are superseded. Physical scale remains uncalibrated by default.

For the subsequent manual measured-height override, continuous CLI streaming and
corrected-count calibration workflow, see [FLOW-CALIBRATION-STREAM.md](FLOW-CALIBRATION-STREAM.md).

This estimator only produces diagnostic state. Its output has no connection to
the controller, desired attitude/rate, mixer, throttle, arming, receiver or
ESP-NOW. It does not use `ModelState::velocity` or `desiredVelocity`.

The UART packet model is still experimental. Good framing does not establish
physical units, checksum semantics, quality semantics, or internal rotational
compensation. Physical flow velocity remains **provisional**, even after scales
are entered. Default scales and correction gain are zero. No fixed zero bias,
focal length, FOV, rotational coefficient or physical scale is invented.

## Existing sources and conventions

| Quantity | Existing source | Units / interpretation |
| --- | --- | --- |
| Body acceleration | `Sensor/AccelSensor.h`, `ModelState::accel` | Filtered, aligned, calibrated specific force, m/s²; includes +g on Z at level rest |
| Gyro diagnostics | `Sensor/GyroSensor.cpp`, `ModelState::gyro` | Filtered, aligned rad/s |
| AHRS gyro input | `ModelState::gyroImu` | Gyro filtered for attitude estimation, rad/s |
| Attitude | `Fusion.cpp`, `ModelState::angleQ`, `angle` | Quaternion body to AHRS world; Euler radians |
| Height | `Sensor/BaroSensor.h`, `ModelState::baroAltitude` | Meters relative to startup altitude baseline |

The accelerometer pipeline already applies sensor/board alignment and bias
removal. No second I2C acquisition or duplicate AHRS is used. No existing
gravity-compensated world acceleration was found in this path.

The convention follows `helper_3dmath.h::accelToEuler/eulerToQuaternion`, the
roll/pitch rows and motor-position labels of `Output/Mixers.h`, and the direct
roll/pitch error signs in `Controller.cpp`: body **X forward, Y left, Z up**.
Positive roll lowers the right side; positive pitch lowers the nose. Positive
right-handed yaw turns forward toward left. MSP attitude negates firmware yaw
for its display convention. Check actual sensor/board alignment on hardware;
the diagnostic estimator does not change those settings.

Only Mahony and Madgwick currently enable diagnostic attitude validity. Some
other fusion modes do not consistently maintain `angleQ`. The existing
Mahony/Madgwick magnetometer branch is disabled in this repository, so “world”
means the AHRS reference frame, **not an assured north/east frame**; yaw can drift.

## Exact math

Normalize the existing finite quaternion by its magnitude, then use the existing
`VectorFloat::getRotated` operation, which computes `q * (0,v) * conjugate(q)`:

```text
accel_world = rotate(accel_body, q)
linear_accel_world = accel_world - (0, 0, 9.80665)       [m/s²]

vx_imu += linear_accel_world.x * imu_dt
vy_imu += linear_accel_world.y * imu_dt
vx_est += linear_accel_world.x * imu_dt
vy_est += linear_accel_world.y * imu_dt

corrected_x = raw_x - bias_x                           [counts/frame, assumed]
corrected_y = raw_y - bias_y

v_body.x = -corrected_y * flow_scale_y * height / flow_dt
v_body.y = -corrected_x * flow_scale_x * height / flow_dt
v_body.z = 0
v_flow_world = rotate(v_body, q)                       [m/s, provisional]

vx_est += K * (v_flow_world.x - vx_est)                 [once per valid frame]
vy_est += K * (v_flow_world.y - vy_est)
```

Observed orientation remains **right +raw X, left -raw X, forward -raw Y,
backward +raw Y**. Scales are positive magnitudes; the transform supplies signs.
`flow_scale_x/y` have units **1/count** (meters of planar travel per meter of
height per count; often described as rad/count for a small-angle image model).
`flow_dt` is seconds. K is dimensionless, per accepted frame, in [0,1]. K=0
disables flow corrections; K=1 replaces the predicted horizontal velocity with
that frame's flow velocity. No velocity decay or extra moving average exists.

The count/frame interpretation has **not** been determined from the unknown
packet protocol. This implements a named, provisional displacement/frame model
for hardware validation. If the module reports a rate, pre-scaled velocity, or
another quantity, division by dt would be incorrect. Do not tune around that.
Use level translations first: the simplified body-plane model does not correct
tilted-camera ground-plane geometry, slant range or rotational optical flow.

## Timing, freshness and task ownership

`SensorManager` captures only successful filtered accel updates (nominally
400 Hz). It publishes them through a bounded nonblocking mailbox. After existing
AHRS fusion, the fusion task copies quaternion, Euler and filtered gyro into a
second mailbox. `SerialManager::update` consumes that snapshot on the serial
task. The estimator, runtime settings, calibration and CLI all live on that
task. Mailbox contention drops a copy instead of waiting or spinning. Prediction
therefore runs at up to the successful accel rate, with no fixed 400 Hz dt.

Each accel sequence is predicted at most once. IMU dt is the unsigned difference
between successful accel timestamps. Startup/reset primes timing without
integration. Zero dt, intervals above 50 ms, stale input (50 ms), unsupported
attitude modes, invalid quaternion magnitude and non-finite inputs/results are
excluded. Missed copies use elapsed time with the latest acceleration; gaps over
50 ms are not integrated. This is diagnostic integration, not a lossless IMU
recorder. Velocity holds its prior value across invalid periods and can drift.

`FlowUart::update` calls a consumer immediately after **each** successfully
decoded frame, including every frame in a bounded 64-byte UART batch. It passes
the existing lifetime valid-frame counter as a sequence. The estimator consumes
each sequence once and never polls/re-fuses the same latest packet. Parser
framing, raw/repeat fields, packet bytes and accumulation semantics are unchanged.

Host decode timestamps are not sensor exposure timestamps. Buffered batches
cannot yield reliable individual dt values. A detected backlog and the first
frame after parser errors are excluded from calibration/physical velocity;
every decoded frame still reaches raw/corrected diagnostics and accumulation.
After an excluded frame, the next usable frame primes timing. Flow dt must be
at least 5 ms and below the existing 250 ms freshness deadline. This guard is not
an assertion of packet sample rate. Serial polling/USB/CLI latency adds jitter;
unknown packet timestamps prevent exact reconstruction of sensor timing.

Flow/height age >=250 ms is invalid. Valid height also requires a completed baro
startup baseline, finite positive altitude, a finite nonnegative minimum height,
and altitude >= minimum. `BaroSensor` only exposes a dated copy after an existing
successful altitude update; filter, compensation, bias and rate behavior are
unchanged. Failed pressure reads do not refresh the height timestamp.
`HeightSample` is a separate input contract so a future rangefinder can replace
the height provider without changing the estimator math.

Missing bias, active zero calibration, unset/nonpositive/non-finite scales,
invalid gain, invalid height, stale/invalid IMU, bad frame timing and non-finite
velocity all prevent fusion. Fields 6/11/12 remain unidentified diagnostics.
Parser-valid framing cannot detect all corrupted payloads without a known
checksum. Completion prints and one-shot debug prints can interrupt acquisition;
the timing guards handle that, but debug is not a precision motion logger.

## Zero calibration and commands

`flow_calibrate_zero` collects **100** fresh, isolated valid frames, normally
about four seconds at 25 Hz. Its timeout is eight seconds. Zero/insufficient
samples fail. Welford mean/M2 accumulation uses doubles and rejects non-finite
inputs. Reported population standard deviations are `sqrt(M2 / N)`. There is no
unvalidated spread threshold: inspect spread and repeat if the drone moved.
Raw int16 packet values themselves cannot encode NaN/Inf, but the calibration
and estimator math still guard non-finite values.

Completion/failure prints once to the originating CLI stream while CLI is active.
If CLI was left, no text is injected into MSP; status remains available through
the next debug command. A failed recalibration retains the previous valid bias;
no corrections occur during the calibration window. Status values are idle=0,
collecting=1, complete=2, failed=3.

| Command | Effect |
| --- | --- |
| `flow_calibrate_zero` | Start/restart runtime 100-frame zero calibration |
| `flow_zero_reset` | Cancel calibration and clear bias/calibrated flag/spread; retain velocities |
| `flow_estimator_reset` | Zero IMU/flow/fused velocities, prediction/correction counters, timing and last correction; retain bias and settings |
| `flow_estimator_debug` | One current diagnostic snapshot; unavailable flow velocity prints `NA` |
| Existing `flow_reset` | Reset only existing flow accumulation, as before |
| Existing `flow_debug` | Raw packet/parser/accumulation snapshot, as before |

Estimator reset retains sequence guards and the lifetime diagnostic consumed
count so already-consumed frames cannot be reused. Neither reset touches UART,
baro bias, motors, PID or arming.

| Runtime CLI parameter | Default | Meaning |
| --- | --- | --- |
| `flow_scale_x` | 0 | Positive scale for raw camera X; zero disables physical flow velocity |
| `flow_scale_y` | 0 | Positive scale for raw camera Y; zero disables physical flow velocity |
| `flow_min_height` | 0 | Minimum positive relative height in meters; choose explicitly for bench tests |
| `flow_vel_correction_gain` | 0 | Per-frame gain in [0,1]; default makes estimator IMU-only |

Use existing syntax `set flow_scale_x <measured_value>` and `get flow_`.
These settings take effect without reboot, but **are not saved by `save`** and
must be reapplied after reboot. EEPROM `ModelConfig` size/version is unchanged;
the existing storage loader otherwise rejects saved config when its size changes.
No writable rotation-compensation setting is exposed while no validated model
exists. `flow_rotation_compensation_enabled=0`, `flow_rot_comp_x=0`, and
`flow_rot_comp_y=0` make the pending state explicit.

## Hardware procedure

1. Place the drone completely stationary.
2. Ensure the downward camera sees a textured surface.
3. Do not touch the drone.
4. Run `flow_calibrate_zero`.
5. Wait for calibration completion; review sample count, biases and spread.
6. Run `flow_estimator_debug`.

Corrected X/Y should fluctuate around zero. Individual samples need not equal
zero. Repeat after changed lighting, texture, height or temperature if the
stationary bias changes. Software cannot establish stationarity from these
unknown packet fields; hands-off calibration is essential.

For scale calibration, keep the camera level and use a textured stationary plane:

1. Position the camera at a **measured clearance**, e.g. 0.50 m. Record the actual
   clearance and `relative_m` separately. Run `flow_calibrate_zero` at that height.
2. Run `flow_reset`, then `flow_estimator_reset`. Record the calibrated bias.
3. Translate exactly 0.50 m along one axis over measured elapsed time T, without
   rotating or changing height. Stop and record `flow_debug` promptly.
4. From the same accumulation window, obtain N and sums. Compute
   `C_x = sum_raw_x - N*bias_x`, `C_y = sum_raw_y - N*bias_y`.
   They are integrated bias-corrected counts under the displacement/frame model.
   Stationary waiting contributes noise, so minimize it and repeat the trial.
5. With measured h, derive `scale_x = signed_right_distance / (h*C_x)` for
   right/left trials; `scale_y = signed_backward_distance / (h*C_y)` for
   forward/backward trials. Numerator and count have matching signs; both scales
   should be positive. Reject tiny denominators, lost/corrupted-frame trials,
   substantial height variation or appreciable rotation. T gives independent
   mean ground-truth speed `distance/T`; T cancels from displacement-based scale.
6. Repeat right, left, forward, backward; repeat at 0.30 m and 0.60 m and at
   different travel times/speeds. If inferred scales change strongly with height
   or speed, report the displacement/frame model as incorrect or unsupported;
   do not hide that with tuning. Verify stationary bias before/after trials.
7. Enter measured scales and an explicit `flow_min_height`. Inspect `vx_flow`,
   `vy_flow` and validity with gain still zero. Only after signs/units/height are
   credible, choose a diagnostic correction gain in [0,1] and reset the estimator.
   Reset between runs to separate initial IMU drift from flow corrections.

**Height limitation:** the barometer is startup-relative altitude, not range.
Starting on a table and then lifting 0.5 m does not imply 0.5 m camera-to-floor
clearance. A camera mounting offset also matters. Do not absorb an unknown
baseline/ground offset into flow scales. Compare `relative_m` with actual camera
clearance; if they do not agree, current physical velocity has that systematic
error. This phase deliberately does not add a guessed height offset or alter
the baro baseline. A later measured-height/range provider is required where
relative altitude cannot represent clearance. Baro drift/noise and its existing
3 Hz filtering/latency remain visible in scaled velocity.

Later rotation-only test: keep the camera approximately above one ground point,
tilt/rotate without translation, and record gyro rad/s, raw flow and corrected
flow from successive diagnostic snapshots. Test roll, pitch and yaw separately.
Nonzero correlated optical motion indicates residual rotation sensitivity, but
does not identify geometry or prove the absence/presence of internal compensation.
Camera pivot motion and one-shot timing must be accounted for. Compensation
stays OFF until module semantics and geometry are validated.

## Example output

Illustrative excerpt, not a hardware capture (other attitude/acceleration/gyro,
raw/repeat/unknown-field, freshness and counter fields also print):

```text
FLOW ESTIMATOR DEBUG: diagnostic only; runtime settings
model=provisional displacement/frame; rotation uncompensated
active=1.00000
imu_valid=1.00000
linear_x_mps2=0.01000
linear_y_mps2=-0.02000
flow_bias_calibrated=1.00000
calibration_status=2.00000
calibration_samples=100.00000
bias_x=-31.42000
bias_y=6.87000
stddev_x=2.10000
stddev_y=3.00000
corrected_x=0.42000
corrected_y=0.13000
relative_m=0.50000
height_valid=1.00000
height_source=baro_startup_relative_not_ground_range
flow_velocity_valid=0.00000
vx_flow_mps=NA
vy_flow_mps=NA
scale_x=0.000000000
scale_y=0.000000000
vx_imu_mps=0.01200
vy_imu_mps=-0.01800
vx_est_mps=0.01200
vy_est_mps=-0.01800
correction_gain=0.00000
last_flow_correction_age_ms=NA
flow_rotation_compensation_enabled=0.00000
flow_rot_comp_x=0.00000
flow_rot_comp_y=0.00000
```

## Files and verification

New: `lib/Espfc/src/MotionEstimator.h` (math, calibration, validity and mailbox),
`test/test_motion_estimator/test_motion_estimator.cpp`, and this document.

Modified for this phase:

- `lib/Espfc/src/Model.h`: separate diagnostic state and mailboxes.
- `lib/Espfc/src/SensorManager.h`, `SensorManager.cpp`: successful accel snapshot
  and post-AHRS publication; existing fusion calls and scheduler behavior retained.
- `lib/Espfc/src/Sensor/BaroSensor.h`: dated height copy, no baro math/filter change.
- `lib/Espfc/src/Device/FlowUart.h`: optional per-frame consumer and timing hints;
  decoding, packet representation and accumulation retained.
- `lib/Espfc/src/SerialManager.cpp`: diagnostic prediction, flow consumption and
  one-shot calibration completion dispatch on the serial task.
- `lib/Espfc/src/Cli.h`: four runtime float parameters, calibration/reset/debug
  commands; float printing preserves small scales.
- `test/imu.ini`: include the new estimator suite.
- `test/test_baro_mag/test_baro_mag.cpp`: verify failed pressure reads do not
  refresh exposed diagnostic height.

Run from the repository root:

```text
pio test -c test/imu.ini -e native
pio run -e esp32
```

The focused suite includes real gyro/accel/mag/baro drivers and existing AHRS
dependencies. It covers 33 existing tests plus 19 estimator tests: signed biases,
raw preservation, mean/spread, no/insufficient/invalid/non-finite samples,
timeouts, calibration/reset isolation, level/analytic roll/pitch/combined gravity,
world yaw transforms, irregular-dt integration, wrap/stall guards, signs/scales,
gain behavior, missing calibration/scales, minimum/stale/invalid height, stale
flow/IMU, exactly-once consumption, UART batch/error handling and no decay.
Hardware timing, stationary bias, physical scales and rotation sensitivity still
require the procedures above. No firmware is flashed by these commands.

Final verification: **52/52 tests passed** across all five suites. The ESP32
target built successfully: flash **987,001 / 1,048,576 bytes (94.1%)**, RAM
**81,552 / 327,680 bytes (24.9%)**. `git diff --check` passed. Build products are
`.pio/build/esp32/firmware.bin` and merged `.pio/build/esp32/firmware_0x00.bin`.
Logs are `.pio/phase2-tests.log` and `.pio/phase2-build.log`. Hardware testing and
flashing were not performed.
