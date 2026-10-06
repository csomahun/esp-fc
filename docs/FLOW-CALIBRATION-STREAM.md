# Measured-height override and estimator streaming

For the subsequent full packet capture, per-field statistics, reset window IDs,
and investigation of the unsupported height model, see
[FLOW-PACKET-DIAGNOSTICS.md](FLOW-PACKET-DIAGNOSTICS.md).

This extends Phase 2 diagnostics only. It does not connect estimates to motors,
PID, flight modes, arming, receiver, mixer or desired roll/pitch/throttle. Existing
barometer filtering, startup bias, UART1 optical-flow parsing and observer timing
are unchanged. No scale is automatically calculated or stored.

## Runtime settings and height selection

| Setting | Default | Accepted values |
| --- | --- | --- |
| `flow_height_override_m` | 0 | Finite meters >=0; 0 disables the override |
| `flow_stream_hz` | 5 | Integer 1 through 20 Hz |

Use `set`/`get`, with no reboot. Negative height, NaN, infinity, malformed input,
out-of-range rates and fractional rates are rejected while preserving the old
setting. These settings are runtime-only, like the existing flow scales and gain:
**`save` does not persist them**. Estimator reset preserves settings, zero bias,
calibration status and stream state/configuration.

Height selection is:

```text
override == 0: select normal dated barometric-relative height
finite override > 0: select that measured camera clearance, source=manual_override
invalid override: reject the CLI setting; internal invalid values fail closed
```

The original barometer height sample remains separate and unchanged. The manual
measurement does not depend on barometer freshness or startup calibration and
remains active until explicitly disabled or rebooted. A finite positive override
has `height_valid=1`. Existing `flow_min_height` still gates physical velocity:
a valid manual measurement below that minimum does not enable velocity scaling.
Missing flow bias/scales, stale input, bad frame timing and other Phase 2 validity
guards also still prevent physical flow velocity.

`flow_estimator_debug` includes:

```text
baro_relative_m=-0.30000
height_m=0.20000
height_valid=1.00000
height_source=manual_override
height_override_active=1.00000
height_override_m=0.20000
```

Set `flow_height_override_m 0` to return to `height_source=baro_startup_relative`.
The detailed one-shot debug command remains available.

## Streaming

```text
flow_estimator_stream on
flow_estimator_stream status
flow_estimator_stream off
flow_estimator_stream 10
```

Starting/stopping repeatedly is safe; repeated `on` does not restart the rate
timer. Confirmation reports ON/OFF and the requested rate. No argument reports
status. Streaming is initially off and stops when leaving CLI with Ctrl-D.

For Betaflight Configurator, prefer `flow_estimator_stream 10`: continuous output
can redraw its input field, making manual typing difficult. A whole duration of
1 through 3600 seconds starts a timed window immediately (first snapshot on the
next scheduler visit), using the existing `flow_stream_hz`. A new numeric duration
restarts the deadline. Zero, negative, fractional, malformed or oversized durations
are rejected without changing an active stream. `on` selects unlimited/manual
mode, including when switching from timed mode; `off` still stops either mode.

Status includes `enabled=1 rate_hz=5 mode=timed duration_s=10 remaining_ms=6432`,
or `enabled=1 rate_hz=5 mode=manual`, or `enabled=0`. The unsigned `micros()`
elapsed-time check handles clock rollover; the one-hour bound fits its range.
Expiry is checked even during TX backpressure or partially entered CLI input.
It disables new rows immediately, finishes any already queued row, then queues
exactly one `FLOW estimator stream AUTO STOP, duration=10 s` message through the
same nonblocking TX pump. Delivery can lag the deadline if TX is congested.
No delay/wait or estimator, accumulation, bias or settings reset is involved.

Use the **hardware UART MSP CLI**, such as the ESP32 board's USB-to-UART bridge.
The UART must be assigned exclusively to MSP. Native USB, Wi-Fi and ports shared
with other functions are rejected: those transports either have potentially
blocking connection behavior or report synthetic TX capacity. The optical-flow
RX port is never used as a stream output.

Rows use `FLOWEST,key=value,...` followed by one newline. Example excerpt (actual
rows also contain all fields listed below):

```text
FLOWEST,timestamp_ms=12345,raw_x=-20,raw_y=-150,corrected_x=11.42,corrected_y=-156.87,linear_ax_world=0.03,linear_ay_world=-0.11,vx_imu=0.02,vy_imu=-0.04,vx_flow=NA,vy_flow=NA,vx_est=0.02,vy_est=-0.04,height_m=0.2,height_source=manual_override,height_valid=1,flow_measurement_valid=1,flow_velocity_valid=0,imu_valid=1,field6=196,field12=196,frame_dt_s=0.04,samples=50,sum_corrected_x=20,sum_corrected_y=-300,window_ms=2000
```

Fields: `timestamp_ms`, `raw_x/y`, `corrected_x/y`, `linear_ax_world`,
`linear_ay_world`, `vx_imu`, `vy_imu`, `vx_flow`, `vy_flow`, `vx_est`, `vy_est`,
`height_m`, `height_source`, `height_valid`, `flow_measurement_valid`,
`flow_velocity_valid`, `imu_valid`, `field6`, `field12`, `frame_dt_s`, `samples`,
`sum_corrected_x/y`, `window_ms`. Acceleration is m/s², velocity m/s, height
meters, time milliseconds except frame dt in seconds. Timestamp is snapshot
uptime, not a sensor exposure timestamp. Unknown fields 6/12 are not quality gates.
Unavailable/non-finite flow velocity prints `NA`; corrected flow/sums print `NA`
before zero calibration. Frozen IMU-derived values remain identifiable using
`imu_valid`. Physical velocity is still the provisional Phase 2 model.

The scheduler formats at most one bounded row at each requested interval. It
never catches up with bursts. A single fixed buffer is drained in chunks of at
most 64 bytes per output-port visit, only when TX room is available. On the
ESP32, actual IDF TX-ring free space is used with a 64-byte bookkeeping reserve:
Arduino's FIFO fallback when its TX ring is full is deliberately avoided. There
is no stream flush, delay, TX-completion wait, dynamic allocation or growing
output queue. Under backpressure it retains one row and skips new snapshots;
actual output can therefore be slower than requested, never faster.

Sensor processing and other round-robin UART visits continue between chunks.
The stream reads estimator state; it does not call prediction, fusion, reset or
parser routines. Existing calibration completion messages and commands are kept
between rows. CLI RX on the output port is deferred while a row is being queued,
so command-response latency can increase under TX pressure; other ports continue
to be serviced. No new row starts during a partially typed command. One-shot
CLI messages still use the existing CLI output mechanism.

Formatting and enqueueing have bounded CPU cost, not zero cost. Unit tests verify
scheduling/backpressure behavior; unchanged hardware sensor rates and parser
error counts should be checked during the bench log. Hard real-time latency has
not been measured on the board. At high requested rates or low UART baud rates,
expect reduced delivered row rate. Use the default 5 Hz first.

## Corrected accumulation

`flow_debug` now retains the existing raw sums and additionally reports:

```text
sum_corrected_x = sum_raw_x - samples * current_bias_x
sum_corrected_y = sum_raw_y - samples * current_bias_y
```

These are derived in double precision from all parser-accepted frames since
`flow_reset`, not just the 5 Hz streamed snapshots. Before calibration they print
`NA`. `flow_reset` clears the underlying raw window, so corrected sums also become
zero; it leaves bias and estimator state intact. No Phase 1 parser/accumulator
logic changed.

The calculation applies the **current bias to the entire window**; it does not
track a history of bias changes. Calibrate first, then reset the window, and keep
bias fixed throughout each trial. Recalibration during a window changes its
derived sums retroactively; restart that trial. The stream includes cumulative
sums/sample count/window time so intermediate snapshot loss does not discard
flow counts. Do not integrate only the downsampled instantaneous stream values.

## Hardware workflow

1. Place the drone completely stationary over a textured surface. Begin logging
   the hardware UART terminal. Enter CLI using `#` if needed.
2. Run `flow_calibrate_zero` and wait for completion. Inspect bias/spread.
3. Set measured camera-to-ground clearance, for example:

   ```text
   set flow_height_override_m 0.20
   set flow_stream_hz 5
   flow_estimator_reset
   flow_reset
   flow_estimator_stream 10
   ```

4. Hold completely still for two seconds.
5. Move exactly 0.50 m in one direction over measured time, keeping camera height
   constant and the drone level. A two-second movement gives 0.25 m/s mean speed.
6. Hold still for another two seconds.
7. Wait for `FLOW estimator stream AUTO STOP, duration=10 s`, then run
   `flow_debug` and save the terminal log. Manual sessions started with `on`
   still use `flow_estimator_stream off`.
8. Repeat separately forward, backward, right and left, resetting the accumulation
   window between trials. Repeat at measured height 0.40 m. Recheck stationary
   zero bias and repeat calibration if it changed.

`flow_estimator_reset` leaves the override, scales, correction gain, zero bias
and stream configuration intact. Keep correction gain at zero while validating
counts/scales; physical flow velocity remains `NA` until both scales are set.
No need to enter invented scales just to collect counts.

## Offline scale equations

For approximately uniform frame periods and a **motion-only** mean corrected
count per frame:

```text
v_true = distance / motion_time
scale = abs(v_true) * frame_dt / (abs(mean_corrected_flow) * height)
```

Use `flow_scale_x` for camera X counts (right/left movement), and `flow_scale_y`
for camera Y counts (backward/forward movement). Positive raw X means right;
positive raw Y means backward. Body axes remain forward/left/up:

```text
velocity_body.x = -corrected_y * flow_scale_y * height / frame_dt
velocity_body.y = -corrected_x * flow_scale_x * height / frame_dt
```

For the preferred full-window measurement at constant height and bias:

```text
C_x = sum_raw_x - N * bias_x
C_y = sum_raw_y - N * bias_y

flow_scale_x = signed_right_distance / (height * C_x)
flow_scale_y = signed_backward_distance / (height * C_y)
```

Distance and counts have matching signs; both scale magnitudes should be
positive, with units 1/count. For forward motion, both signed backward distance
and C_y are negative. Time cancels from the integrated displacement equation.
For varying dt, full-window counts are preferable to dividing by a mean period.
The before/after stationary periods can be included only insofar as bias-corrected
stationary counts average near zero; repeat trials to quantify that error.
Do not include those rests in a motion-only mean velocity comparison. Stream
timestamps/sample counts and cumulative differences help identify windows, but
5 Hz snapshots cannot identify exact motion endpoints without external timing.

Reject near-zero denominators, rotations, height changes and lost/corrupted-frame
trials. If scales vary strongly with height, direction or speed, the assumed
count-per-frame model is unsupported; report that rather than tuning it away.
Enter only measured scales using `set flow_scale_x ...` and `set flow_scale_y ...`.
Nothing calculates or saves scales automatically. Rotation compensation remains
OFF pending validation.

## Files and verification

Files changed for this extension:

- `lib/Espfc/src/MotionEstimator.h`: runtime settings, height selection and derived sums.
- `lib/Espfc/src/MotionStream.h` (new): bounded formatter, scheduler, TX pump and strict number parsing.
- `lib/Espfc/src/Cli.h`: validated settings, stream commands, height/sum diagnostics and TX admission.
- `lib/Espfc/src/SerialManager.cpp`: service the output-port TX pump between sensor iterations.
- `test/test_motion_estimator/test_motion_estimator.cpp`: height, settings, streaming and accumulation tests.
- `test/test_baro_mag/test_baro_mag.cpp`: verify override leaves actual barometer altitude/bias untouched.
- This document and the link added to `docs/FLOW-MOTION-PHASE2.md`.

Verification commands:

```text
pio test -c test/imu.ini -e native
pio run -e esp32
```

Logs: `.pio/flow-calibration-tests.log`, `.pio/flow-calibration-build.log`.

Verification after timed auto-stop: **65/65 tests passed** across all five current
sensor/device and estimator suites, including four additional timed-mode tests.
ESP32 build succeeded: **991,461 / 1,048,576 bytes flash (94.6%)**,
**82,536 / 327,680 bytes RAM (25.2%)**.
`git diff --check` passed. Firmware was built but not flashed; stream timing and
calibration measurements on physical hardware remain to be checked.

Timed-mode changes are limited to `MotionStream.h`, `Cli.h`,
`test/test_motion_estimator/test_motion_estimator.cpp`, and this document.
Logs: `.pio/flow-timed-tests.log`, `.pio/flow-timed-build.log`.
The repository-wide `pio test -e native` was also attempted; its build encounters
existing Windows ArduinoFake `Print::print/println` overload ambiguities in
unrelated CLI paths (`size_t` / unsigned long long). That suite cannot execute
through this build failure; see `.pio/flow-timed-all-native.log`.
