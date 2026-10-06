# Height observer fix and hardware validation

No firmware was flashed. No live settings were applied. This change concerns the
relative-height observer and its diagnostics. Motor mapping, QUADX mixer, receiver,
ANGLE/rate PID, FLOW axes/scales/rotation coefficients/PI signs, and IR control
behavior are unchanged. There is no altitude throttle controller.

## Findings and reproducible failure

The original baseline used >=1.8 seconds / >=40 samples, capped at 64, with raw
pressure standard deviation <=6 Pa and first/last-quarter means differing by
<=2 Pa. The supplied 4.431692 Pa standard deviation alone passes the first limit.
It does not prove the failed window passed the quarter-mean criterion. Moreover,
`pressure_unstable_retry` could remain visible while the next window was already
collecting (the reported 19 samples). Without the rejected raw window, its exact
trigger cannot be recovered. Short quarter windows made noise-driven rejection
plausible and the single result string obscured the trigger.

The old observer's critical defect was its loss of correcting authority:

```
e = filtered_baro_height - predicted_height
trust_target = clamp(noise_threshold / max(raw_height_noise, abs(e)), 0.15, 1)
e_limited = clamp(e, -outlier_limit, +outlier_limit)
height += (1 - exp(-position_gain * trust * dt)) * e_limited
velocity += velocity_gain * trust^2 * dt * e_limited
```

With default velocity gain 1, minimum trust 0.15 and innovation cap 0.75 m, the
maximum opposing velocity correction per second was 0.016875 m/s?. A residual
0.05 m/s? bias can exceed that authority. Increasing disagreement reduced trust,
which further weakened correction. Bias froze after calibration, disarmed
stationary states had no zero-velocity constraint, and validity allowed heights
up to 100 m and velocities up to 20 m/s without checking barometer disagreement.
Consequently the runaway could remain valid and be supplied to FLOW.

The frozen pre-fix observer in the host regression reproduces this mechanism:
following clean startup, both observers receive the same 200 Hz IMU with
0.05 m/s? bias plus deterministic noise and ~28.6 Hz pressure noise (approximately
4.43 Pa SD). After over 60 seconds of biased/noisy operation:

| Observer | Relative height | Vertical velocity | Valid |
|---|---:|---:|---|
| Original | 19.330437 m | 1.347487 m/s | Yes |
| Fixed | 0.046645 m | 0 m/s | Yes |

This reproduces the failure class, not the unavailable original hardware time
series. Alternating pressure noise alone did not trigger the old runaway; the
regression uses a fixed-seed varying sequence and preserves the old source.

The source audit found **no milliseconds/seconds error and no missing 1/dt**.
IMU timestamps are converted from microseconds with `1e-6`. Acceleration is m/s?,
rotated from body to world using the existing normalized attitude quaternion;
world Z then has 9.80665 m/s? subtracted. Positive acceleration/height is upward.
Both pressures are Pa, the pressure ratio uses double precision, and relative
height is `44330 * (1 - (pressure / baseline)^0.19029495)` metres.
Inertial prediction already required a valid baseline; it did not intentionally
integrate while baseline-invalid. However, the old baseline-zero initialization
was immediately overwritten by reacquiring the final noisy barometer sample.

## Current baseline algorithm

The stationary hardware follow-up supersedes this report's original four-second
restart/strict short-window criteria. See [HEIGHT-GROUND-CALIBRATION.md](HEIGHT-GROUND-CALIBRATION.md)
for the current sliding algorithm, 15 Pa gross-noise / 6 Pa two-second stability
limits, 20-second retry, complete-window diagnostics, and latest validation.
The observer equations and protections below are unchanged.

## Observer and bias behavior

Baseline acquisition initializes height, velocity, and acceleration integration
history to exactly zero and returns before processing that last pressure as an
observer correction. No prediction occurs before a baseline. Explicit ground
calibration clears height/velocity/history immediately. `height_estimator_reset`
clears fusion/filter state but preserves baseline and bias; the next pressure
reinitializes from filtered barometer. `height_reset_all` also clears baseline
and bias and starts ground calibration. Both are disarmed-only.

Initial vertical bias is the mean of stationary IMU samples during baseline
collection. After baseline acquisition, a disarmed stationary condition sustained
for 500 ms permits bias adaptation with `dt/(10 + dt)` (10-second time constant).
It also suppresses inertial prediction and anchors height to filtered barometer
and velocity to zero on each accepted barometer update. The pressure baseline
is not adapted. Gyro/acceleration criteria cannot distinguish perfectly constant
translation from rest; this constraint is therefore restricted to disarmed bench
operation. It does not apply in flight.

Outside that condition, prediction and correction are:

```
a = LPF(world_vertical_acceleration - gravity - estimated_bias)
h_pred = h_prev + v_prev * imu_dt + 0.5 * a * imu_dt^2
v_pred = v_prev + a * imu_dt
innovation = filtered_baro_height - h_pred
trust_target = clamp(noise_threshold / max(raw_height_noise, 0.001), 0.25, 1)
Kh = 1 - exp(-position_gain * trust * baro_dt)
Kv = velocity_gain * trust * baro_dt
h_final = h_pred + Kh * innovation
v_final = v_pred + Kv * innovation
```

Trust is smoothed by the existing 1 Hz PT1. It depends on pressure-derived noise,
not growing observer disagreement. The full innovation supplies correction;
there is no corrective innovation cap and no squared trust in velocity correction.
The separate raw pressure outlier/reacquisition gate remains in place.
`position_gain` is 1/s, `velocity_gain` is 1/s?, Kh dimensionless, Kv 1/s.
This is a continuous-gain observer discretization, not a dimensionless beta that
needs division by dt. Both correction signs oppose the prediction error.

Internal conservative limits invalidate nonfinite states, |height| >10 m,
|velocity| >3 m/s, or |filtered baro minus fused height| >1.5 m. Sustained
stationary confirmation additionally rejects |velocity| >0.25 m/s. Disarmed
recovery resets to filtered barometer with zero velocity on an accepted sample,
counts the event, and restores validity only after checks pass. Armed divergence
is latched invalid until disarm/reset. No output clamp disguises the state.

Fresh valid barometer with invalid IMU retains the filtered-barometer fallback,
initialized on the next accepted pressure update. Fallback-to-fused also resets
to barometer/zero velocity. The short interval awaiting that update is invalid.
Barometer freshness is 150 ms; fused prediction can bridge an outage only to the
configured `height_baro_timeout_ms` (default 500 ms). FLOW's auto-height accessor
independently rejects unsafe/stale states. Existing FLOW overrides are unchanged.

## Diagnostics

All capture commands are disarmed-only, exclusive, fixed-storage and nonblocking.
They print an acknowledgement, collect without periodic output, then drain stored
results using the existing bounded TX queue (at most 64 bytes per service call).
Native USB and hardware UART use the initiating CLI port. Arming aborts/discards
capture and stops its dump. No settings are applied automatically.

| Command | Duration / purpose |
|---|---|
| `height_baro_characterize 10` | 5?30 s; native compensated pressure before height filtering, up to 1200 records; works with no baseline |
| `height_accel_characterize 10` | 5?30 s; streaming statistics of unique IMU snapshots, no per-loop output |
| `height_observer_capture 10` | 1?10 s; every consumed new barometer frame, up to 320 detailed observer records |
| `height_soak 60` | 1?60 s; only 60 one-second statistic buckets, no large per-sample soak log |
| `height_diagnostic_status` / `height_diagnostic_cancel` | Status/cancel any of those four modes |
| `height_capture 5` | Existing 10 Hz height capture, up to 100 records |
| `height_analyze 0.20` | Analyze the last completed height capture against a known relative height |
| `height_step_analyze 0.20 0.50` | Conservative 10 Hz low-high-low analysis for filtered barometer and fused height |
| `height_status` / `height_debug` | Compact status / detailed observer and FLOW state |
| `height_calibration_status` | Window statistics, individual criteria, current and previous rejection reasons |
| `height_counters` | Baseline/init/fallback/invalid/recovery/divergence/outlier/math-error counters |
| `height_compare` | Baro and fused heights, diagnostic baro derivative and fused velocity, camera heights; never changes source |
| `height_estimator_reset` / `height_reset_all` | Preserve baseline / clear baseline and bias |
| `flow_height_debug` | Relative height + single camera offset, selected FLOW source/value, validity and gates |

Barometer results include native delivered rate, mean/sample SD/min/max/range,
median/MAD, temperature mean/SD, altitude-equivalent noise, naive mean error,
0.5/1/2-second windows and window-mean statistics, first/second-half means and
linear pressure drift. Sample independence is explicitly not assumed. Rates
refer to sensor snapshots consumed by SerialManager, not synthesized 10 Hz data.
Capacity overflow is counted. Median/MAD use the upper middle value for even N.

Accel results include body XYZ/magnitude, roll/pitch radians, gyro rad/s,
vertical acceleration before/after bias, bias, and filtered acceleration.
For residual mean b, the reported uncorrected ten-second drift is `10*b` m/s
and `50*b` m, strictly diagnostic; stationary anchoring does not use these values.

Observer records preserve previous state, accumulated prediction changes,
predicted state, actual gains/corrections, final state, source and event/reason.
Reset/anchor/fallback events have explicit corrections. Runtime math counters
check final = predicted + correction within float tolerance. They should stay
zero. Baseline initialization explicitly starts a fresh zero-origin trace.

Soak validity is elapsed-time weighted across scheduler updates, with native
sample validity separately reported. It therefore accounts for invalid intervals
without incoming pressure frames. Height/noise means in buckets are native-frame
statistics; empty buckets remain visibly empty. Status source counters bridge
brief invalid states between fallback/fused modes. Counters reset at boot, not
on manual baseline reset.

Known-height quality labels use >=20 valid samples, >=90% valid fraction, no
drops, sample SD <=0.1 m, range <=0.3 m and absolute mean error <=0.1 m for GOOD.
These are diagnostic labels, not flight certification. Percent error at zero is
`NA_ZERO_REFERENCE`. The step analyzer needs complete valid captures, stable
initial/high/returned plateaus and discernible 10/90% crossings. It otherwise
reports insufficient/unreliable data. Estimated settling time is measured from
observed crossings, not an unavailable external motion trigger. At 10 Hz, an
instantaneous sampled step can have a measured rise time of zero (unresolved
below one sample period); do not interpret it as zero sensor latency.

Filter defaults are unchanged: median-of-five and height barometer PT1 1.5 Hz,
acceleration LPF 8 Hz. A five-sample median has roughly two sample intervals of
lag (~65?70 ms); the 1.5 Hz PT1 time constant is ~106 ms. A 1 Hz or 0.5 Hz PT1
would increase that time constant to ~159 or ~318 ms. The supplied summary is
insufficient to choose a lower cutoff. Collect characterization/step data first.

## Host replay and tests

`python tools/height_replay.py --self-test` builds the production header-based
observer with host g++ and checks deterministic 65-second replay, stationary
bounds, equations and malformed-input rejection. No firmware filesystem/parser
is added. For external synchronized raw logs:

```
python tools/height_replay.py input.csv --output replay.csv
```

Optional `--set height_baro_lpf_hz=1.5` arguments affect only the offline instance.
The exact CSV header is:

```
timestamp_us,pressure_pa,temperature_c,accel_x,accel_y,accel_z,q_w,q_x,q_y,q_z,gyro_x,gyro_y,gyro_z,imu_valid,baro_valid,armed
```

Each row is one unique IMU sample (acceleration m/s?, gyro rad/s, normalized
body-to-world quaternion, uint32 microseconds). Leave pressure empty when there
is no NEW pressure update; do not repeat old pressure on every IMU row. Flags are
0/1. Include stationary startup data to establish a baseline. Timestamps must
advance; uint32 rollover is supported. The observer trace alone is not a raw
high-rate IMU recording and cannot reconstruct missing IMU history. No actual
hardware raw CSV was supplied, so only synthetic replay has been verified.

Full suite command: `pio test -c test/all_native.ini -e native`.
Focused command: `pio test -c test/imu.ini -e native`.
The default `pio test -e native` builds unrelated firmware CLI code and fails on
existing ArduinoFake Windows size_t Print/String overloads. The new host-only
config explicitly compiles real test dependencies, supplies missing legacy Unity
hooks, and uses GCC packed-bitfield layout on MinGW to match the ESP32 compiler.
It does not modify production receiver, mixer or flight control.

Final validation (2026-10-02):

- Full suite: **311/311 tests pass across all 14 suites**, including 29 height tests.
- Offline replay self-test: pass (deterministic 65-second trace and equations).
- Exact `pio run -e esp32s3`: **SUCCESS**, 27.74 seconds.
- Static RAM: **199424 / 327680 bytes (60.9%)**.
- Firmware flash: **1027733 / 6553600 bytes (15.7%)**.
- No warnings/errors in the final incremental ESP32-S3 build log.
- No flash/upload command was run. Physical hardware retest remains outstanding.

Logs are `.pio/height-all-native.log` and `.pio/height-final-build.log`.
Static RAM use includes the fixed diagnostic buffers; it is not a measurement of
runtime task-stack/heap high-water marks. The initial pre-fix build used 137296
bytes, so this diagnostic implementation adds approximately 62 KB of static RAM.

## Props-removed hardware retest

Keep the aircraft disarmed, remove propellers, and keep `flow_hold_enable = 0`
and `flow_height_override_m = 0`. Retain the measured camera ground clearance
(e.g. the supplied 0.05 m) without adding it to the relative-height measurements.
Wait for each command's complete dump before starting another capture. Do not
recalibrate at the elevated test positions.

1. On the stationary ground reference: `height_baro_characterize 10`.
2. Still stationary: `height_accel_characterize 10`.
3. Run `height_calibrate_ground`; remain stationary for at least 4?5 seconds.
4. Run `height_calibration_status`. Require ACCEPTED and all acceptance checks.
5. Run `height_status`. Check baseline, sensor/fusion validity, near-zero height
   and velocity, exact reason and selected source.
6. Run `height_observer_capture 10`, stationary. Save the entire output.
7. Run `height_soak 60`, stationary. Expect no multi-metre drift, zero anchored
   velocity, time-valid fraction close to one, and inspect recoveries/invalidations.
8. Lift to relative +0.10 m, hold still, let the filters settle, run
   `height_capture 5`, then `height_analyze 0.10` after its dump completes.
9. Repeat separately at +0.20, +0.30 and +0.50 m, using the corresponding actual
   height in `height_analyze`.
10. Hold at +0.20 m, start `height_capture 10`, hold about two seconds, move to
    +0.50 m, hold about three seconds, return to +0.20 m and hold through completion.
11. Run `height_step_analyze 0.20 0.50`; an unreliable result means repeat the
    movement/plateaus and inspect the raw capture, not accept fabricated timings.
12. Run `flow_height_debug`, then `height_compare` and `height_counters`.
    Camera height must equal relative height + offset exactly once. Math-error
    counters must be zero; every recovery/divergence needs explanation.

Only after these measurements are reasonable should automatic FLOW height be
used in flight. This task does not enable VELOCITY_PI or flash firmware.

## Files changed for this fix

- `lib/Espfc/src/HeightEstimator.h`: observer, baseline integration, bias,
  stationary constraint, validity/recovery, trace and counters.
- `lib/Espfc/src/HeightStatistics.h`: bounded baseline window and statistics.
- `lib/Espfc/src/HeightSettings.h`: runtime telemetry only; no persistent layout change.
- `lib/Espfc/src/HeightDiagnostics.h`: native-rate characterization/observer/soak recorder.
- `lib/Espfc/src/HeightCapture.h`: completed-capture analyzers.
- `lib/Espfc/src/Cli.h`: diagnostic commands, capture transport, status/debug.
- `lib/Espfc/src/SerialManager.cpp`: unique pressure/IMU diagnostic feed.
- `test/test_height_estimator/test_height_estimator.cpp`: observer and tooling regressions.
- `test/test_height_estimator/LegacyHeightEstimator.h`: frozen pre-fix host reproducer.
- `test/all_native.ini`, `test/all_native_sources.py`, `test/host/legacy_hooks.cpp`:
  full native-suite build adapters only.
- `tools/height_replay.cpp`, `tools/height_replay.py`: offline replay/self-test.
- `docs/HEIGHT-ESTIMATOR.md`, `docs/HEIGHT-OBSERVER-FIX.md`: supersession notice and this report.

Other dirty files in the workspace predate this fix and were preserved.
