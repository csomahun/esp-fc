# Real 20 -> 50 -> 20 cm recording

The fixture `test/data/height_20_50_20_real.txt` is unchanged. SHA256:
`a24b08ff0ff2e209d60a7c159d5e523985dc26a554b66d78383fefda95be20f0`.
It contains a firmware banner (Oct 1 2026 22:43:46), CLI text, 100 valid HEIGHT
rows at about 10 Hz spanning 9.899997 seconds, and a zero-dropped summary.
Rows contain timestamp_us, pressure_pa, raw_m, median_m, filtered_m,
vertical_accel_mps2, height_m, vertical_velocity_mps, baro_valid and valid.
The existing raw_m/median_m/filtered_m columns describe the barometer path;
height_m is the recorded fused state used as the FLOW filter replay input.

## What can be compared

This is recorded-data postprocessing, NOT an original-versus-new observer replay.
The 10 Hz samples omit native IMU/pressure history, observer initialization,
stationary decisions and configuration. In particular, recorded vertical
acceleration is already processed; interpolation would invent observer inputs.
No estimator gains were changed for this analysis.

Replay median-of-3, then PT1 using alpha=dt/(0.4+dt), with actual row timestamp
differences. Initialize all median entries and the PT1 to the first fused sample
(0.4250553 m). Previous filter history is unknown. This initial condition affects
LOW statistics. Production filtering runs on accepted native pressure updates,
about 30 Hz; a median-of-3 at 10 Hz has more delay. These figures are not a claim
about exact production latency. Camera offset is absent; no physical camera
height is invented. `--camera-offset` explicitly supplies an assumed offset.

All values below are metres except delays. Plateau windows are LOW 0..2.8 s,
HIGH 4.6..7.3 s, RETURN 8.6..9.9 s, with 0.2 ms tolerance for timestamp jitter.
They are window means, not proof that the observer has settled.

| Metric | Recorded fused | Median only | PT1 only | Median + PT1 |
|---|---:|---:|---:|---:|
| LOW mean | 0.291779 | 0.300360 | 0.323590 | 0.330901 |
| HIGH mean | 0.712691 | 0.720129 | 0.721398 | 0.723563 |
| RETURN mean | 0.323636 | 0.313004 | 0.302149 | 0.296878 |
| LOW -> HIGH | +0.420912 | +0.419768 | +0.397808 | +0.392662 |
| HIGH -> RETURN | -0.389055 | -0.407125 | -0.419249 | -0.426685 |
| Whole-record peak | 0.906758 | 0.904325 | 0.874321 | 0.873926 |
| Rise-window peak (2.9..4.6 s) | 0.679734 | 0.669876 | 0.604882 | 0.586153 |
| Overshoot above measured HIGH mean | 0.194068 | 0.184197 | 0.152923 | 0.150363 |
| Peak above nominal 0.50 m | 0.406758 | 0.404325 | 0.374321 | 0.373926 |
| RETURN minus LOW | +0.031857 | +0.012644 | -0.021441 | -0.034023 |

Median alone removes only 0.002433 m of peak; PT1 alone removes 0.032437 m;
together they remove 0.032833 m (about 3.6%). This is a sustained overshoot,
not a single spike. Contributions of stationary damping (tau_v=0.3 s) and slow
stationary position correction CANNOT be measured from this recording.
New raw fused peak, damped velocity and stationary-detection time are unavailable.
Maximum absolute recorded velocity is 0.4767753 m/s; RETURN mean recorded
velocity is about +0.174 m/s. Filtering height does not fix this velocity.

The filtered step and return error satisfy the broad delta/return targets, but
HIGH mean error +0.224 m and peak error +0.374 m fail the practical height target.
Overshoot above its own HIGH mean is still 0.150 m, above the preferred 0.10 m.
Trimming 0.2/0.3 s from plateau boundaries makes filtered HIGH means
0.748549/0.767250 m; boundary uncertainty does not explain away the failure.
Minimum replayed filtered relative height is +0.174437 m. A nonnegative camera
offset preserves positivity, but the capture does not identify the actual offset.

## Delay definition and timing inconsistency

Use a COMMON level, 0.5022346 m (midpoint of recorded LOW/HIGH means), and linear
interpolation between adjacent recorded rows. Rise crossings: recorded 3.760098 s,
filtered 4.268875 s, added filter delay 0.508777 s. First falling crossings AFTER
each signal's main peak: recorded 6.718380 s, filtered 7.601228 s, added delay
0.882849 s. These are signal-processing delays, not physical sensor latencies.
The raw peak is at 6.099915 s and filtered peak at 6.299876 s. Raw height falls
through the midpoint before the stated physical descent at 7.4 s. This exceeds
the stated boundary uncertainty; do not interpret the negative raw motion delay
as meaningful physical latency. True rise/fall latency requires synchronized
independent height/motion timing. JSON also includes each signal's own midpoint
crossings and offsets from approximate movement start, for transparency.

## Reproduce without changing fixture

```powershell
python tools/analyze_height_fixture.py test/data/height_20_50_20_real.txt --output docs/height_20_50_20_metrics.json --csv docs/height_20_50_20_filtered.csv
python -m unittest discover -s test/host -p test_height_real_analysis.py
```

## New native observer capture

`height_native_capture <1..60>` captures the exact inputs CONSUMED by the observer
at its native update rate, without interpolation. It requires an already valid
baseline and valid height, disarmed CLI, and no other capture/stream. It does not
reset the observer. Acquisition of the ground baseline itself is outside its scope.
A versioned scalar checkpoint preserves filter histories, integrators, reference
pressure, bias, timestamps/sequences, stationary timers, validity, source,
configuration and all three runtime time constants. Each subsequent public
context/IMU/pressure/tick call is recorded in order with its actual `now` timestamp.
Duplicate mailbox samples ignored by the observer are omitted. IMU records include
sample timestamp/sequence, validity, body acceleration (m/s^2), gyro (rad/s), and
attitude quaternion. Pressure records include sample timestamp/sequence, validity,
compensated Pa and temperature. Pressure-update verification rows contain live
height, velocity, median/FLOW height, filtered baro, bias and state flags.
Baseline acquisition's inactive working buffer and diagnostic-only trace text
are not serialized; neither influences subsequent observer updates with baseline valid.

Binary HRP1 records stream through a fixed 32768-byte TX queue. Each service visit
writes at most 256 bytes and only within advertised port TX capacity. No waits,
allocation, printing, or I/O in the sensor ISR. It consumes roughly 35 KB additional
static RAM. Insufficient transport bandwidth ABORTS explicitly with overflow; no
silent decimation. Footer carries record count, drop count, result and FNV-1a
checksum. Arming, baseline loss, configuration change or CTRL-C aborts. CLI input
is ignored during capture/drain except CTRL-C, preventing ASCII contamination.
Successful footer resumes normal CLI. No motor/control configuration is touched.
A stalled host can leave a bounded queue waiting to drain; reconnect/reset ends it.

Use a dedicated host recorder, NOT the Configurator CLI display for binary output.
Native USB is recommended: 115200-baud hardware UART may be insufficient. The host
requires pyserial (also present in the PlatformIO Python environment). This records
observer inputs after sensor preprocessing; it cannot replay upstream AHRS/sensor
processing, which is not necessary to replay this height observer.

Props removed; boot stationary and wait for successful ground calibration. Leave
FLOW HOLD disabled. Disconnect Configurator, open the same native USB COM port with:

```powershell
python tools/capture_height_native.py COM7 .pio/height-native-real.hrp --seconds 10
```

Replace COM7 with the actual port. Starting the command does not calibrate or change
any settings. Repeat LOW/rise/HIGH/descent/LOW; record independent movement timing
if possible. Keep the firmware source revision alongside the recording: the
checkpoint schema is version 1 and exact replay requires the matching equations.
No flashing is performed by either host tool. Do not type other CLI commands until
recording finishes. CTRL-C sent to the device cancels; partial/aborted files are
not accepted as complete regression replays.

Build and run the host observer from the SAME source used for the firmware:

```powershell
g++ -std=c++14 -Ilib/Espfc/src -Ilib/AHRS/src tools/height_native_replay.cpp -o .pio/height_native_replay.exe
.pio/height_native_replay.exe .pio/height-native-real.hrp .pio/height-native-real.csv
```

The decoder rejects missing/truncated/overflow/aborted/bad-checksum logs, verifies
live state flags and numeric outputs, and exports fused/velocity/median/FLOW/camera
heights plus stationary and ground decisions. Float verification tolerance is
1e-4 because host and ESP32 math libraries may round differently; inputs and state
are recorded without decimal truncation. Camera column is filtered + saved offset;
consult the valid column before treating it as a usable FLOW height.
Use these inputs for future explicitly labelled ablations; do not fit gains to
invented intermediate samples from the older 10 Hz file.

## Files changed for this request and validation

- Firmware: `lib/Espfc/src/HeightEstimator.h` (codec friend only),
  `HeightReplayCodec.h`, `HeightNativeReplay.h`, `Cli.h`, `SerialManager.cpp`.
- Host tools: `tools/analyze_height_fixture.py`, `capture_height_native.py`,
  `height_native_replay.cpp`.
- Tests: `test/test_height_estimator/test_height_estimator.cpp`,
  `test/host/test_height_real_analysis.py`, `test_height_native_integrity.py`.
- Reports: this document, `FLOW-HEIGHT-SMOOTHING.md` cross-reference,
  `height_20_50_20_metrics.json`, `height_20_50_20_filtered.csv`.
- Real input fixture: unchanged; host-side only, not compiled into firmware.

Validation on this revision:
- Full native suite: 323/323 passing across 14 suites (including FLOW HOLD).
- Recorded-data regression: 5/5 passing.
- Native recording integrity tests: 7/7 passing (complete, truncation, missing
  footer, checksum, drops, aborted result, trailing bytes).
- Actual host decoder on synthetic native capture: 654 records, 28 verification
  rows, maximum numerical difference 0. This verifies tooling, not real accuracy.
- ESP32-S3 build: SUCCESS; static RAM 237600/327680 bytes (72.5%),
  flash 1037473/6553600 bytes (15.8%). No firmware flashed.
- Native serial throughput on real hardware remains to be validated. Overflow is
  detected and invalidates the recording; it never silently yields an exact replay.
- No estimator gain, horizontal FLOW scale, velocity PI, PID, mixer, motor or
  receiver configuration changes were made for this request.
