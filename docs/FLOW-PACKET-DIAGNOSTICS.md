# Optical-flow protocol diagnostics

This phase adds packet capture/statistics and makes diagnostic reset boundaries
explicit. It does not change the optical-flow physics, axis transform, scales,
correction gain, estimator prediction/correction, motor mapping, PID, mixer,
receiver, arming, sensor calibration or barometer state. Firmware is not flashed.

## What is confirmed by source inspection

The path is `Device/FlowUart.h::push/update` -> per-frame callback in
`SerialManager.cpp::update` -> `MotionEstimator::onFlow`. Packet diagnostics are
an additional read-only consumer after that callback.

| Packet bytes | Parser representation | Existing estimator use |
| --- | --- | --- |
| 0, 1 | Must equal `77 0E` | Framing admission only |
| 2–3 | `int16_t rawX`, signed little-endian | Bias calibration, corrected X, provisional velocity model |
| 4–5 | `int16_t rawY`, signed little-endian | Bias calibration, corrected Y, provisional velocity model |
| 6 | `uint8_t field6` | None; diagnostics only |
| 7–8 | `int16_t repeatX`, signed little-endian | None; diagnostics only |
| 9–10 | `int16_t repeatY`, signed little-endian | None; diagnostics only |
| 11 | `uint8_t field11` | None; diagnostics only |
| 12 | `uint8_t field12` | None; diagnostics only |
| 13 | Must equal `99` | Framing admission only |

`signedLE` constructs a uint16 and interprets its sign bit by subtracting 65536
for values >=32768. The resulting X/Y and repeats are int16 throughout parser
storage and dispatch. There is **no scaling, sign inversion, saturation,
filtering, averaging or truncation** applied to these values before they reach
`MotionEstimator`. Conversion from int16 to float for bias calculations is exact;
the subsequent fractional bias subtraction is float arithmetic. Diagnostic
accumulation sums values, but is not fed back into the estimator.

Repeat values are **not even a validity requirement**: a raw/repeat mismatch
increments diagnostics but the frame still reaches the estimator. Fields 6, 11
and 12 do not affect parser or estimator validity. In particular, equality or
inequality of fields 6/12 is not a quality check. Header/length/footer framing,
partial-frame timeout, freshness and host timing reliability are the known
checks. No checksum is implemented because no checksum semantics are known.
“Valid” in these diagnostics means accepted by the existing framing parser,
not confirmed measurement accuracy or payload integrity.

All 14 bytes of each accepted packet are copied into `FlowSample::packet`.
Previously only the latest packet was retained; now each accepted frame also
contributes to capture statistics. There is no full-history packet recorder:
low-rate rows still show snapshots and may skip intermediate packet contents.
Rejected candidate packets/noise are discarded during resynchronization, with
error counters retained; their individual bytes are not logged.

The parser does not command or enforce a camera frame rate. It reports accepted
frames per actual elapsed one-second window, rounded to integer Hz. It consumes
up to 64 already-available bytes per selected UART visit. The reported ~25 Hz is
a hardware observation, not a firmware constant. The new summary computes
accepted capture frames / capture duration; compare it with `flow_debug rate_hz`
on hardware. No new hardware rate measurement was made during implementation.

## What the measurements imply, and what remains unknown

User measurements for approximately 0.50 m rightward travel:

| Measured height | Absolute corrected X count change |
| --- | --- |
| 1.00 m | 8076 |
| 0.42 m | 5830–6035 |
| 0.16 m | 7050 |

The observed low/high-height count ratio is about **0.873**, whereas an exact
inverse-height model predicts **6.25** (about 50,475 counts at 0.16 m). These
measurements do not support the provisional fixed-scale inverse-height model
under the stated test conditions. Repeatability at one height does not identify
the packet's physical units.

The latest observation, **right -> negative X, left -> positive X**, conflicts
with the earlier hardware mapping used by Phase 2. This is recorded as new
measurement evidence; **the existing body/world transform and signs are left
unchanged**, as requested. Diagnostic rows expose signed wire values directly.

Nothing in the inspected parser path accounts for a camera-height-dependent
rescaling or saturation that could explain these count totals. The physical
meaning of X/Y, their integration period, any processing inside the camera,
the meaning of repeated X/Y, fields 6/11/12, and any internal rotation/height
compensation remain unknown. This capture does not prove an alternative model.
Do not tune or hardcode scales from these measurements yet.

## Reset path and the reported carry-over

The original `flow_reset` handler already called
`_model.state.flow.accumulation.reset(micros())`, and `FLOWEST` read that same
object. Its reset used a default-constructed accumulator, clearing sums/counts/
field statistics and assigning the reset timestamp. That code alone does not
reproduce a successfully executed reset followed immediately by a window with
10,000 old samples and hundreds of seconds elapsed. The specific hardware/UI
carry-over cause remains **unconfirmed**.

The reset is now centralized in `MotionStream::resetDiagnostics`, which:

- Clears all global raw/repeat sums, sample and mismatch counts, field sums,
  equality counts, min/max statistics, and the window timer.
- Resets the independent packet statistics/deltas/error-counter baselines if a
  packet capture exists. A reset during capture keeps its original stop deadline.
- Clears an unsent cached stream snapshot; if a partial row was already queued,
  terminates its remaining local output with a newline. Bytes already sent or
  accepted by the hardware UART cannot be recalled.
- Advances diagnostic window IDs and prints an explicit zero-count acknowledgement.

Example acknowledgement:

```text
FLOW accumulation reset, window_id=2, packet_window_id=1, samples=0, delta_sum_raw_x=0, delta_sum_raw_y=0, delta_sum_corrected_x=0, delta_sum_corrected_y=0.
```

No calibration bias, scale, height override, estimator velocity, lifetime parser
counters, UART state or flight-control state is reset. A partial incoming packet
is retained and counts in the new window when decoding completes. The first
new accepted sample changes the fresh sample count from 0 to 1.

`FLOWEST` and `flow_debug` now include `window_id` and all four `delta_sum_*`
fields. Confirm the reset acknowledgement and matching global window ID when
checking the first new row. If a command acknowledgement is absent, its execution
has not been confirmed. Regression tests exercise the exact reset/reset/start
sequence with 12,000 old samples and a deliberately queued old snapshot.

## Commands and capture windows

Existing commands remain. New command:

```text
flow_packet_stream 8
```

Duration is a whole 1–3600 seconds. Invalid durations leave the active session
unchanged. It uses `flow_stream_hz` (default 5 Hz, range 1–20), the existing hardware
UART CLI restrictions, timed scheduler, and capacity-limited TX pump. No `delay`,
flush or serial-completion wait is added. Full rows and each summary line are
sent in bounded chunks; backpressure reduces output rate rather than blocking
for TX space. Capture callbacks continue to count every accepted camera frame,
including frames in UART batches with unreliable individual exposure timing.

A packet capture starts its own fresh statistics window without resetting the
global `flow_reset` window, lifetime parser counters or estimator. Packet and
estimator output share one stream: starting another session replaces the current
one. A timed packet capture that reaches its deadline produces the final summary;
explicit cancellation/replacement abandons the unfinished capture. Existing
`flow_estimator_stream off` can cancel either output mode if needed.

Recommended protocol experiment:

```text
flow_calibrate_zero
```

Wait for successful calibration, then:

```text
set flow_height_override_m 0.42
set flow_stream_hz 5
flow_estimator_reset
flow_reset
flow_packet_stream 8
```

`flow_estimator_reset` is optional and explicitly resets only the motion state;
`flow_reset` and the packet capture itself do not do that. Hold still before/after
the controlled translation, keep the measured height fixed, and save the entire
terminal log through the final summary/AUTO STOP. Repeat stationary and movement
trials at each height. Check the window IDs/counts and framing-error deltas.

## Row format and units

`FLOWPKT,key=value,...` rows include:

- `timestamp_ms`: host snapshot uptime; `frame_index`: lifetime accepted-frame
  index (deliberately not reset by `flow_reset`); `frame_timestamp_us`: host
  decode timestamp. A first snapshot can show the last pre-start packet with
  capture `samples=0`; inspect its timestamp/index rather than treating it as
  a newly captured frame.
- `frame_dt_s`: elapsed host decode time between capture frames, or zero before
  the second frame; `frame_timing_reliable` exposes isolated/batched timing.
  This is not a known camera exposure/integration time. Batched frames can have
  identical timestamps; no synthetic 25 Hz dt is invented.
- `raw_x/y`, `repeat_x/y`, `field6`, `field11`, `field12`, `x_match`, `y_match`,
  `field6_field12_match`, and `packet` (all 14 bytes as 28 hexadecimal characters).
- `corrected_x/y`, current `bias_x/y`, `bias_calibrated`; corrected values are
  `NA` before calibration. Raw packet values never change.
- `height_m`, `height_source` (normal relative barometer or measured override).
- `gyro_x/y/z` in **rad/s**; `roll/pitch/yaw` in **degrees**, using firmware
  attitude signs. These are the latest IMU diagnostic snapshot, not a precisely
  synchronized camera exposure measurement. `imu_valid` and `sample_valid` are included.
- `window_id`, `samples`, `window_ms`, `delta_sum_raw_x/y`,
  `delta_sum_corrected_x/y` for the independent packet window.

`FLOWEST window_id` is the global accumulation ID; `FLOWPKT window_id` is the
packet capture ID printed by its start command. Reset acknowledgement labels
both IDs explicitly. Values from different window types must not be mixed.

## Final summary and corrected deltas

At timeout, statistics freeze. An already queued row finishes, then the same
nonblocking TX path emits:

```text
FLOW PACKET WINDOW SUMMARY
FLOWPKTSUM,window_id=...,valid_frames=...,invalid_frames=...,header_errors=...,footer_errors=...,timeout_errors=...,window_ms=...,packet_rate_hz=...,header=770E,footer=99
FLOWPKTSTAT,field=raw_x,samples=...,sum=...,mean=...,min=...,max=...,stddev=...
...
FLOWPKTSUM,x_repeat_mismatches=...,y_repeat_mismatches=...,field6_field12_mismatches=...,field11_unique=...,bias_changed=...,corrected_samples=...
FLOWPKTSUM,delta_sum_raw_x=...,delta_sum_raw_y=...,delta_sum_corrected_x=...,delta_sum_corrected_y=...,bias_start_x=...,bias_start_y=...
FLOW packet stream AUTO STOP, duration=8 s
```

Separate numeric statistics are emitted for raw X/Y, repeated X/Y, fields 6, 11
and 12. Standard deviation is population `sqrt(M2/N)` using Welford accumulation
in double precision. Field11 uniqueness is the exact count of observed byte
values (256-value bitset). Empty windows report count/sum zero and mean/min/max/
stddev `NA`. Header/footer constants are reported separately; they are fixed
for all accepted packets. Invalid-frame/error counts are capture-window deltas,
not lifetime totals. Error deltas are host-observed before expiry; discarded
noise bytes and invalid candidate packets are distinct counters, not proven
counts of corrupt camera transmissions.

Packet-window corrected sums integrate each accepted frame minus its active
calibrated bias. They are available only if every captured frame had a valid
bias; otherwise `NA` with `corrected_samples` showing coverage. `bias_changed`
marks calibration changes during capture. Keep bias fixed for physical trials.

The existing global `flow_debug`/`FLOWEST` corrected sum behavior remains
`sum_raw - N * current_bias` (retroactive if bias changes). With constant bias,
both definitions agree for the same frames. Packet and global raw sums are exact
signed 64-bit integer sums. All four packet deltas reset to zero internally on
packet start or `flow_reset`; before calibration, corrected output stays `NA`
rather than pretending a zero-bias physical measurement.

## Overflow and precision limits

- Int16 packet X/Y span -32768 through 32767. No pre-estimator clipping is present.
- Global signed sums use int64, and unknown-field sums use uint64. At 25 Hz and
  worst-case signed values, int64 overflow would take roughly 357,000 years.
  Global uint32 sample/lifetime counters wrap much sooner, after about 5.44 years
  at 25 Hz. These limits do not explain 10,000 old samples after a reset.
- The global unsigned-microsecond window duration wraps after about **71.6 min**.
  Reset that diagnostic window for each trial; a 400-second window is not near wrap.
- Global corrected sums use double arithmetic with a float-calibrated bias.
  Very long runs and bias error can affect corrected sums, even while integer raw
  sums remain exact. Do not infer physical drift solely from a corrected total.
- Timed packet windows are bounded to one hour (about 90,000 frames at 25 Hz),
  well within counters and double-precision numeric range. Their raw sums can
  exceed int32 at extreme values, so int64 is used. A 70,000-sample signed-extreme
  regression checks this explicitly. Streaming formats floating diagnostics to
  finite decimal precision; integer raw sums are printed without narrowing.

## Files and verification

- `lib/Espfc/src/Device/FlowUart.h`: diagnostic window ID on reset; packet decoding unchanged.
- `lib/Espfc/src/FlowPacketWindow.h` (new): per-frame window statistics and summary formatting.
- `lib/Espfc/src/MotionStream.h`: packet mode, summary TX, delta fields and centralized diagnostic reset.
- `lib/Espfc/src/Cli.h`: packet command, reset acknowledgement and delta output.
- `lib/Espfc/src/SerialManager.cpp`: read-only diagnostic observation/per-frame callback.
- `test/test_motion_estimator/test_motion_estimator.cpp`: six packet/reset/statistics regressions.
- This report and a link from `docs/FLOW-CALIBRATION-STREAM.md`.

Run `pio test -c test/imu.ini -e native` and `pio run -e esp32`.
Logs: `.pio/flow-packet-tests.log`, `.pio/flow-packet-build.log`.
No hardware flash or new physical camera measurement is performed.

Final verification: **71/71 tests passed** across all five sensor/estimator suites
(65 existing tests plus six new packet/reset test cases). ESP32 build succeeded:
**997,025 / 1,048,576 bytes flash (95.1%)**, **83,672 / 327,680 bytes RAM (25.5%)**.
`git diff --check` passed. The reset/start sequence, all-window clearing and
state preservation, numeric statistics/mismatches, full 14-byte output, batch
capture, timing recovery, timeout, frozen summary and 64-bit sums are covered.
