# FLOW/gyro temporal association audit — 2026-10-14

**TIMING_MODEL_PROVISIONAL / ROTATION_MATRIX_PROVISIONAL.** Nested outer-session
validation consistently selects 50–60 ms earlier gyro windows and improves held
prediction. The logs do not identify a physical optical exposure timestamp or
prove a one-frame firmware queue. No 60 ms shift or calibration matrix is installed.

One narrower timestamp-reference defect was corrected: the gyro observation used
the accelerometer publication timestamp. Gyro now has a separate **copy/observation
timestamp**, while the original accel timestamp, freshness checks, sequence and
all existing bias/height logic remain unchanged. This is not a measurement of the
gyro conversion instant or correction of filter phase delay. Its contribution to
the historical 60 ms optimum is UNKNOWN, not assumed equal to 60 ms.

## Exact runtime path

| Stage | Actual implementation and timestamp meaning |
|---|---|
| Optical integration | UNKNOWN. No sensor timestamp, exposure duration or manufacturer protocol definition is available in the audited repository. |
| Physical UART first/last byte | Not timestamped by this parser. `SerialDevice` presents already-buffered bytes; physical edge times cannot be reconstructed. |
| Scheduler | `SerialManager::update` first reads the latest IMU mailbox, calls `motion.predict`, then visits serial ports round-robin. `_flow.update(*stream, micros(), consumer)` receives one host poll timestamp. |
| Parser first byte | `FlowUart::push` sets `_frameStartUs=now` when accepting a header. This is a poll/decode observation, not UART wire arrival. |
| Parser complete packet | `FlowUart::update` passes the SAME `now` to all `push` calls within that drain. On byte 14, `push` assigns `sample.timestampUs=now`, publishes `_state.sample`, increments `validFrames`, then invokes the consumer. It is the drain-entry clock, not a fresh clock read at the last byte. |
| Parser assembly | `assemblyUs=now-_frameStartUs`; a packet already fully buffered has assembly 0 even though serial transmission took time. Fragmented packets span poll times. |
| Publication observation | New trace `publish_observed_us` is `micros()` at consumer entry, immediately after parser publication. It is an upper-bound observation of publication, NOT exact physical RX or exposure time. |
| Estimator call | Consumer calls `MotionEstimator::onFlow(sample,sequence,height,sample.timestampUs,timingReliable,publishObservedUs)`. Its existing `now` argument remains the poll timestamp. |
| FLOW endpoints | `onFlow` computes `elapsed=sample.timestampUs-_flowTime`, then assigns `_flowTime=sample.timestampUs`. `frameDt` is nonzero only with a usable previous boundary and bounded elapsed time. |
| Gyro interval | `updateControlVelocity`: `intervalStartUs=timestampUs-lround(frameDt*1e6)`, end=`timestampUs`. `FlowGyroWindow::integrate(start,end)` integrates **[previous decoded frame endpoint, current decoded frame endpoint]**. No exposure-center correction exists. |
| Gyro source | `GyroSensor::read/filter` produces aligned, calibrated, filtered `_model.state.gyro`; this is not unfiltered conversion-time gyro. `SensorManager::publishMotionImu` copies it with attitude after fusion. |
| Old gyro clock | `captureMotionAccel` created accel timestamp/sequence; `publishMotionImu` retained them while attaching later gyro/attitude. `predict` incorrectly used this retained accel timestamp for its gyro-history insertion. |
| Fixed gyro clock | `ImuSample::gyroTimestampUs` is sampled adjacent to copying gyro; `gyroTimestampValid` identifies that clock. `predict` inserts gyro under this timestamp. Legacy/test producers without the field retain their previous timestamp fallback. Runtime publisher always supplies it. |
| Observation cadence | Mailboxes contain latest snapshots, not a gyro FIFO. `predict` ignores repeated accel-derived sequence values. The history therefore contains serial-consumed IMU observations, NOT every 800 Hz gyro conversion. |

Files/functions: `Device/FlowUart.h::{push,update,recover}`, `SerialManager.cpp::update`,
`SensorManager.cpp::{captureMotionAccel,publishMotionImu,updateDelayed,fusion}`,
`Sensor/GyroSensor.cpp::{read,filter}`, `MotionEstimator.h::{predict,onFlow,updateControlVelocity}`,
`Control/FlowGyroWindow.h::integrate`. No timestamp comes from the optical packet.

The history has 192 points. Integration is causal zero-order hold: each observed
rate applies until the next point, clipped at the requested boundaries. It does
not use a future gyro VALUE to interpolate backward. Gaps above 10 ms reject,
duration above 120 ms rejects, and terminal last-value extension above 5 ms rejects.
Partial results can exist on rejection; only `coverage_valid=1` establishes a full
integral. The new first/last/count metadata does not change these calculations.
Microsecond arithmetic is modular; the existing wraparound tests remain passing.

## Specific hypotheses: evidence versus unknowns

| Hypothesis | Audit finding |
|---|---|
| Firmware delays optical values one frame | Not found. Current packet is decoded then consumed immediately with its own incremented host sequence. |
| Current accumulator belongs to previous frame | Not found. There is no resetting gyro accumulator in this path; a timestamped history is queried for the current interval. |
| Wrong reset at FLOW event | Not found. History is continuous; `_flowTime` advances for every consumed distinct packet, including rejection. An unreliable interval forces subsequent priming rather than extending across it. |
| Double buffering shifts a whole FLOW frame | Not found in parser→estimator. Downstream controller mailboxes may delay control use, but capture rows are taken from the estimator's current frame. |
| Endpoint versus midpoint | Endpoints define an interval correctly. Relabelling that SAME interval at its midpoint changes nothing. Treating the endpoint as exposure center would shift the interval earlier by half its duration; this is a distinct unproven model. |
| Sensor reports previous completed exposure | UNKNOWN. The framing alone cannot distinguish displacement, filtered displacement, instantaneous rate or internally delayed output. |
| Gyro timestamp equals accel timestamp | Confirmed code defect for gyro-history association; separated in this change. Magnitude on historical hardware cannot be recovered from available rows. |
| UART serialization explains 60 ms | At 115200 baud, 14 bytes × 10 bits/byte = 1.2153 ms for 8N1; this alone does not explain 60 ms. Actual saved baud must be checked. Inter-byte gaps and sensor-side buffering are not logged. |
| Scheduler/parser backlog | >14 available bytes latches batch-unreliable; max64 bytes drained per call. Assembly>5 ms and parser recovery also reject timing. A lone delayed packet can still appear isolated. These checks do not prove low exposure-to-host latency. |
| One missing sensor frame | No sensor sequence exists. Host `validFrames` counts parsed packets. An 80 ms host interval can pass duration checks; code cannot prove the received displacement integrates both physical periods. |

The packet is 14 bytes, header `77 0E`, footer `99`. Signed little-endian X/Y
come from bytes2–3/4–5; repeated fields from7–8/9–10; bytes6/11/12 have unknown
semantics. Neither a checksum nor optical quality/exposure semantics are established.
The estimator assumes integrated displacement; the parser only establishes framing
and signed numbers. Existing protocol docs explicitly acknowledge this limit.

## Read-only raw temporal diagnostic

New command, disarmed:

```text
flow_time_trace
```

Every distinct FLOW frame updates a serial-task-owned 32-row ring. Query dumps
the latest 32 rows oldest first, with `retained`, boot/runtime `total` and
`overwritten` counts. It is deliberately bounded, not a claim of recording every
frame of a long flight. No text is emitted during frame processing. Printing can
perturb later scheduling; records already in the ring precede that output.

Each `FLOWTIME` row contains sequence, frame poll and first-byte poll timestamps,
publication-observation timestamp, previous FLOW endpoint, effective flow dt,
integration start/end/midpoint, distinct history points contributing nonzero
duration, delta Roll/Pitch, first/last contributing gyro timestamps, covered duration,
tail extrapolation, timing/coverage flags. All timestamps are uint32 `micros()`.
`previous_known` means the previous usable timing boundary; after an unreliable
frame it is false and effective dt is zero. Actual packet arrival/exposure are
explicitly `UNKNOWN`. Zero points means first/last timestamps are unavailable.
Coverage observation age is `(gyro_end_us-gyro_last_us) mod 2^32` when points>0;
this differs from the bounded terminal-extrapolation field `gyro_tail_us`.

This trace distinguishes host bookkeeping and publication delays; it cannot
measure hidden optical integration or retroactively repair historical captures.
No EEPROM, Blackbox layout, PID, mixer, motors, gains, bias or coefficients changed.
DIRECT control remains unchanged; VELOCITY_PI/calibration gyro integrals use the
new observation timestamp, so this narrowly scoped association change can alter
rotation compensation. It is not described as a purely diagnostic behavior change.

## Frame-local optical trace extension - 2026-10-14

Each stored row now also prints `raw_x`, `raw_y`, `bias_x`, `bias_y`,
`corrected_x`, `corrected_y`, `gyro_delta_norm` and `flow_corrected_norm`.
Raw X/Y are the actual signed parsed FLOW counts. Corrected X/Y are the exact
frame-local estimator values (raw minus that frame's bias), copied alongside
that bias at recording time, not reconstructed from current state during query.
The two norms are computed only while formatting, from the stored Roll/Pitch
integral and corrected X/Y respectively; they are not filters or control inputs.
All previous output fields remain present.

`sequence` is already the correct host FLOW parser publication counter:
`FlowUart::push` increments `validFrames`, `update` passes that value to the
consumer, and `MotionEstimator::onFlow` records it unchanged with this sample and
its currently associated gyro integral. It is not a sensor hardware sequence.
No second counter is needed. Rejected timing frames retain optical observations.
`coverage_valid` describes gyro-history coverage independently of `timing_valid`;
both must be valid for a usable temporal association. A norm does not confer
validity. First-frame and post-rejection priming are unchanged.

Physical UART wire arrival and optical exposure/integration timing remain UNKNOWN.
This extension implements no latency compensation, matrix update, bias algorithm
change or control change. The earlier separate gyro-copy timestamp change above
predates this extension. Recording more fields adds bounded diagnostic work;
build tests do not measure hardware scheduling overhead.

The persistent ring retains 32 rows, about 1.28 seconds at 25 Hz, oldest first.
A row is 80 bytes (previously 60), and the complete trace is 2572 bytes
(previously 972): exactly **+1600 bytes**. No ring is allocated on the CLI stack.
Native compile-time size assertions and the firmware RAM increase agree.

For the targeted hardware test, remove props, remain disarmed and disable FLOW
control. Stay completely stationary for about 0.5 seconds, make one quick Roll
movement, stop sharply, hold stationary and immediately run `flow_time_trace`.
Do not run any other CLI command first or wait through the short retained window.
Save the entire dump. Repeat separately for Pitch with the same stationary ->
quick movement -> sharp stop -> stationary -> immediate dump sequence. Compare
gyro and optical onset, peak and stop by `sequence`, considering both validity
flags. Apparent same-frame, one-frame, 1.5-frame or two-frame response is diagnostic
evidence, not an automatic calibration or compensation update. This task does
not flash firmware; the test requires the extended build to be installed separately.

Extension verification: full native suite **393/393 PASS**; ESP32-S3 build
**SUCCESS**; static RAM **244104/327680 bytes (+1600)**; flash
**1095141/6553600 bytes (+704)**; actual Xtensa `Cli::execute` frame
**928/1536 bytes (+16)**. Stack measurement covers the dispatcher, not total
nested task stack. `git diff --check` passes with existing line-ending warnings.
Tests exercise frame-local bias changes, optical identity, invalid timing,
first/reprime behavior, exact gyro deltas, chronological overwrites and formatted
output; existing controller regressions remain passing. No upload was performed.

Files changed for this extension: `FlowTimeTrace.h`, `MotionEstimator.h`,
`time_association_tests.h`, `test_flow_velocity.cpp`, and this document.
Logs: `.pio/flow-time-optical-tests.log`, `.pio/flow-time-optical-build.log`.
The verification table below records the preceding timing-audit build.

## Fixed-candidate bench follow-up - 2026-10-14

Further timing investigation is deferred. No 50-60 ms shift is implemented.
The next step is fixed full/diagonal subtraction validation, documented in
[FLOW-ROTATION-BENCH.md](FLOW-ROTATION-BENCH.md), with exact temporary CLI commands,
objective criteria, an offline analyzer and translation-workflow readiness.

The existing 32-row trace now additionally records frame-local `bias_valid`,
`height_valid`, `gyro_coverage_valid`, `rotation_valid`, `rX`, `rY`, `tX`, `tY`.
`gyro_coverage_valid` copies the estimator's combined gyro/IMU/FLOW validity;
`coverage_valid` retains its original history-only meaning. The subtraction
outputs are actual runtime snapshot values, while the offline tool compares both
fixed candidates separately without fitting. Height is reported but not required
for counts-domain comparison. Older logs lacking explicit bias/gyro validity are
not sufficient input for this bench screen.

Current row size is 100 bytes; trace size 3212 bytes, +640 bytes versus the optical
extension above. Final RAM 244744 bytes, flash 1095193 bytes, CLI dispatcher frame
912/1536 bytes. Full native suite 393/393 PASS, new Python tests 5/5 PASS,
ESP32-S3 build SUCCESS, diff check PASS (existing line-ending warnings). Logs:
`.pio/rotation-bench-tests.log`, `.pio/rotation-bench-build.log`.
No controller, coefficient, timing association or persistence behavior changed.
No upload or settings execution occurred. Rotation bench hardware proof remains
NOT DONE until actual suitable traces are supplied and assessed.

## Offline design and interpretation

`tools/analyze_flow_timing.py` reuses all three complete normal sessions (22 captures).
Previously reserved session03 is now explicitly reused in outer CV, not claimed as
a new unseen final holdout. The selection algorithm is fixed: lag0..80 ms step10,
outer whole-session exclusion, inner leave-one-capture-out on the remaining two
sessions. Each model chooses lag using only inner held-capture predictions; its
outer coefficients exclude the entire held session. All variants use common row
support, independent of optical output, including all discrete hypotheses.

Unlike the earlier midpoint interpolation experiment, this analysis integrates
piecewise-constant **logged interval-average** gyro rates over actual shifted
start/end times. Missing temporal coverage rejects a row (2 µs tolerance only for
printed dt rounding). No arbitrary row-index shift or gap interpolation is used.
Positive lag uses only gyro intervals ending no later than the current FLOW frame;
the advanced hypothesis is explicitly noncausal as a runtime proposal. Physical
high-rate gyro waveforms are unavailable, so this is still an approximation.

Full OLS and diagonal OLS weight sessions equally, captures equally within sessions,
and rows equally within each capture. Full Huber IRLS starts from these weights
and robustly downweights per-output residuals (1.345 MAD sigma, maximum30 iterations).
It is a diagnostic alternative, not silently substituted for OLS. Scores are
per-capture mean(X R²,Y R²), then averaged per session. A nearly unexcited channel
can have low/negative R² with small RMS; channel-specific values are also reported.

“Previous FLOW interval” and “one-frame earlier gyro interval” are mathematically
the SAME hypothesis here and are counted once. It uses the actual preceding
contiguous interval and its duration, not a fixed40 ms shift. “Advanced” uses the
following contiguous interval. `endpoint_as_center` moves both boundaries earlier
by half the current duration. `midpoint_label_only` is exactly current association.
An exposure model combining one prior period and half a period is compatible with
an apparent60 ms optimum but is NOT established by this dataset.

Numerical results and final verification follow below.


## Numerical results

| Session/capture | Original usable rows | Common support |
| --- | --- | --- |
| 01/interval_217856688 | 246 | 236 |
| 01/interval_245409163 | 246 | 240 |
| 01/interval_285231635 | 250 | 247 |
| 01/interval_312302932 | 244 | 232 |
| 01/interval_344606790 | 240 | 223 |
| 01/interval_371195416 | 242 | 227 |
| 01/interval_397267233 | 248 | 242 |
| 01/interval_424974174 | 244 | 231 |
| 02/197179480 | 246 | 237 |
| 02/225662743 | 250 | 246 |
| 02/256401563 | 250 | 247 |
| 02/285100385 | 245 | 236 |
| 02/315799046 | 237 | 214 |
| 02/342069007 | 235 | 207 |
| 02/366271510 | 222 | 177 |
| 02/408515150 | 248 | 241 |
| 02/437405266 | 246 | 236 |
| 03/113950775 | 250 | 247 |
| 03/144642011 | 244 | 231 |
| 03/174914611 | 246 | 236 |
| 03/209240766 | 242 | 227 |
| 03/237591941 | 248 | 242 |

| Outer held session | Model | Inner-selected lag ms | Zero held score | Selected held score | Improvement | Held median R² X/Y | Held median RMS X/Y |
| --- | --- | --- | --- | --- | --- | --- | --- |
| 01 | full | 60 | 0.57426 | 0.72123 | 0.14697 | 0.75184 / 0.78626 | 78.297 / 74.111 |
| 01 | diagonal | 60 | 0.47122 | 0.58801 | 0.11679 | 0.75361 / 0.76527 | 77.764 / 77.29 |
| 01 | huber | 60 | 0.57826 | 0.72566 | 0.1474 | 0.76456 / 0.79514 | 78.438 / 75 |
| 02 | full | 50 | 0.50123 | 0.636 | 0.13477 | 0.69332 / 0.61191 | 88.791 / 80.513 |
| 02 | diagonal | 50 | 0.49668 | 0.62822 | 0.13155 | 0.6985 / 0.5836 | 87.898 / 86.342 |
| 02 | huber | 50 | 0.50199 | 0.63022 | 0.12823 | 0.67284 / 0.53486 | 89.97 / 87.521 |
| 03 | full | 60 | 0.57524 | 0.64833 | 0.07309 | 0.50657 / 0.64472 | 131.39 / 108.66 |
| 03 | diagonal | 60 | 0.58602 | 0.66501 | 0.078985 | 0.54027 / 0.63886 | 123.86 / 109.55 |
| 03 | huber | 60 | 0.57296 | 0.63224 | 0.059282 | 0.4843 / 0.64573 | 134.33 / 123.61 |

All three models independently select the same lag in each outer fold: 60/50/60 ms. No outer-session row chooses its own lag. Scores above include both channels, including weak-channel negative R².

| Outer held session | Model | K trained without session: zero | K trained without session: selected lag |
| --- | --- | --- | --- |
| 01 | full | [[-9395.7 / 182.42], [-1366.2 / 7966.6]] | [[-10287 / 165.9], [-1538.6 / 9099.2]] |
| 01 | diagonal | [[-9407.2 / 0], [0 / 8025.2]] | [[-10297 / 0], [0 / 9159]] |
| 01 | huber | [[-9856.5 / -70.635], [-1397.2 / 8455]] | [[-11313 / -373.7], [-1709.3 / 10511]] |
| 02 | full | [[-9185.2 / 302.58], [-1305.8 / 8544.3]] | [[-9977.5 / 306.78], [-1368.4 / 9403.1]] |
| 02 | diagonal | [[-9228.1 / 0], [0 / 8681.6]] | [[-10020 / 0], [0 / 9544.4]] |
| 02 | huber | [[-9743.1 / -5.5997], [-1436 / 8755.6]] | [[-11061 / -390.1], [-1652.3 / 10631]] |
| 03 | full | [[-9508.9 / -1006.3], [-1365.4 / 7933]] | [[-10722 / -1166.2], [-1748.8 / 9288.1]] |
| 03 | diagonal | [[-9375 / 0], [0 / 8096]] | [[-10578 / 0], [0 / 9487.6]] |
| 03 | huber | [[-10072 / -1146.2], [-1357 / 8869.9]] | [[-11367 / -1326], [-1727.4 / 10851]] |

| Outer held/capture | Model | Lag | R² zero X/Y | R² shifted X/Y | RMS shifted X/Y |
| --- | --- | --- | --- | --- | --- |
| 01/interval_217856688 | full | 60 | 0.74593 / 0.54642 | 0.92006 / 0.65571 | 39.679 / 122.22 |
| 01/interval_245409163 | full | 60 | 0.60098 / 0.65012 | 0.73269 / 0.88643 | 98.635 / 36.567 |
| 01/interval_285231635 | full | 60 | 0.58842 / 0.55948 | 0.8047 / 0.77831 | 50.28 / 82.182 |
| 01/interval_312302932 | full | 60 | 0.68453 / 0.73258 | 0.80399 / 0.84295 | 65.291 / 67.948 |
| 01/interval_344606790 | full | 60 | 0.53558 / 0.68069 | 0.68894 / 0.83372 | 83.59 / 80.274 |
| 01/interval_371195416 | full | 60 | 0.65812 / 0.6678 | 0.77099 / 0.79422 | 73.004 / 53.172 |
| 01/interval_397267233 | full | 60 | 0.54352 / -0.097223 | 0.66826 / 0.011749 | 120.61 / 13.318 |
| 01/interval_424974174 | full | 60 | 0.5092 / 0.58204 | 0.63813 / 0.70884 | 116.4 / 99.052 |
| 01/interval_217856688 | diagonal | 60 | 0.74832 / 0.53267 | 0.92397 / 0.64264 | 38.696 / 124.52 |
| 01/interval_245409163 | diagonal | 60 | 0.60331 / 0.6313 | 0.73497 / 0.85291 | 98.215 / 41.614 |
| 01/interval_285231635 | diagonal | 60 | 0.59386 / 0.55647 | 0.80924 / 0.76622 | 49.692 / 84.394 |
| 01/interval_312302932 | diagonal | 60 | 0.68825 / 0.71041 | 0.80794 / 0.82032 | 64.629 / 72.678 |
| 01/interval_344606790 | diagonal | 60 | 0.54275 / 0.67736 | 0.69534 / 0.82691 | 82.726 / 81.901 |
| 01/interval_371195416 | diagonal | 60 | 0.65987 / 0.64695 | 0.77225 / 0.76432 | 72.802 / 56.904 |
| 01/interval_397267233 | diagonal | 60 | 0.54368 / -1.6739 | 0.66849 / -2.003 | 120.57 / 23.216 |
| 01/interval_424974174 | diagonal | 60 | 0.51133 / 0.567 | 0.64001 / 0.6857 | 116.1 / 102.91 |
| 01/interval_217856688 | huber | 60 | 0.74817 / 0.5514 | 0.92878 / 0.65543 | 37.452 / 122.27 |
| 01/interval_245409163 | huber | 60 | 0.61125 / 0.65805 | 0.75765 / 0.91277 | 93.917 / 32.047 |
| 01/interval_285231635 | huber | 60 | 0.58915 / 0.56001 | 0.8092 / 0.78257 | 49.698 / 81.389 |
| 01/interval_312302932 | huber | 60 | 0.68014 / 0.74052 | 0.79078 / 0.83986 | 67.455 / 68.612 |
| 01/interval_344606790 | huber | 60 | 0.53469 / 0.67713 | 0.68626 / 0.80771 | 83.95 / 86.325 |
| 01/interval_371195416 | huber | 60 | 0.66226 / 0.68424 | 0.77147 / 0.83356 | 72.927 / 47.82 |
| 01/interval_397267233 | huber | 60 | 0.54456 / -0.07465 | 0.66953 / 0.045577 | 120.38 / 13.088 |
| 01/interval_424974174 | huber | 60 | 0.50236 / 0.58285 | 0.62045 / 0.69898 | 119.21 / 100.72 |
| 02/197179480 | full | 50 | 0.65627 / 0.69663 | 0.75806 / 0.83317 | 72.412 / 59.381 |
| 02/225662743 | full | 50 | 0.64852 / 0.77206 | 0.78494 / 0.89353 | 75.682 / 40.831 |
| 02/256401563 | full | 50 | 0.4225 / 0.33986 | 0.57795 / 0.47606 | 129.69 / 136.57 |
| 02/285100385 | full | 50 | 0.49614 / -0.088894 | 0.62995 / 0.2058 | 111.93 / 152.68 |
| 02/315799046 | full | 50 | 0.58681 / 0.5111 | 0.70033 / 0.65302 | 109.34 / 80.513 |
| 02/342069007 | full | 50 | 0.4836 / 0.29149 | 0.60619 / 0.43693 | 115.96 / 177.29 |
| 02/366271510 | full | 50 | 0.54643 / 0.30071 | 0.65473 / 0.44608 | 88.791 / 179.42 |
| 02/408515150 | full | 50 | 0.62177 / 0.5721 | 0.79642 / 0.68968 | 67.199 / 79.405 |
| 02/437405266 | full | 50 | 0.56712 / 0.59793 | 0.69332 / 0.61191 | 71.862 / 79.944 |
| 02/197179480 | diagonal | 50 | 0.66462 / 0.68245 | 0.76649 / 0.81405 | 71.138 / 62.692 |
| 02/225662743 | diagonal | 50 | 0.65353 / 0.75058 | 0.79055 / 0.86326 | 74.688 / 46.273 |
| 02/256401563 | diagonal | 50 | 0.42638 / 0.32558 | 0.58249 / 0.45873 | 128.99 / 138.81 |
| 02/285100385 | diagonal | 50 | 0.50588 / -0.083838 | 0.64163 / 0.20626 | 110.15 / 152.64 |
| 02/315799046 | diagonal | 50 | 0.58929 / 0.47735 | 0.70367 / 0.60096 | 108.72 / 86.342 |
| 02/342069007 | diagonal | 50 | 0.48851 / 0.28536 | 0.6122 / 0.42157 | 115.07 / 179.69 |
| 02/366271510 | diagonal | 50 | 0.55336 / 0.28857 | 0.66164 / 0.42863 | 87.898 / 182.23 |
| 02/408515150 | diagonal | 50 | 0.62735 / 0.5546 | 0.80157 / 0.67219 | 66.344 / 81.613 |
| 02/437405266 | diagonal | 50 | 0.57283 / 0.57777 | 0.6985 / 0.5836 | 71.252 / 82.809 |
| 02/197179480 | huber | 50 | 0.67675 / 0.70258 | 0.79875 / 0.8618 | 66.042 / 54.047 |
| 02/225662743 | huber | 50 | 0.66082 / 0.77997 | 0.81136 / 0.92981 | 70.881 / 33.154 |
| 02/256401563 | huber | 50 | 0.42892 / 0.33362 | 0.59825 / 0.43738 | 126.53 / 141.52 |
| 02/285100385 | huber | 50 | 0.50173 / -0.1286 | 0.64874 / 0.013057 | 109.06 / 170.2 |
| 02/315799046 | huber | 50 | 0.59406 / 0.51453 | 0.71628 / 0.66741 | 106.39 / 78.826 |
| 02/342069007 | huber | 50 | 0.48777 / 0.29187 | 0.61666 / 0.44629 | 114.41 / 175.81 |
| 02/366271510 | huber | 50 | 0.54326 / 0.30239 | 0.6455 / 0.46395 | 89.97 / 176.5 |
| 02/408515150 | huber | 50 | 0.62817 / 0.57 | 0.81214 / 0.66894 | 64.552 / 82.016 |
| 02/437405266 | huber | 50 | 0.55963 / 0.58838 | 0.67284 / 0.53486 | 74.222 / 87.521 |
| 03/113950775 | full | 60 | 0.40407 / 0.59961 | 0.45142 / 0.76425 | 141.59 / 91.926 |
| 03/144642011 | full | 60 | 0.50083 / 0.57373 | 0.50657 / 0.63197 | 131.39 / 134.16 |
| 03/174914611 | full | 60 | 0.37901 / 0.5629 | 0.39094 / 0.64472 | 136.14 / 108.66 |
| 03/209240766 | full | 60 | 0.74864 / 0.54483 | 0.80019 / 0.61459 | 67.053 / 135.32 |
| 03/237591941 | full | 60 | 0.72457 / 0.71418 | 0.80246 / 0.87617 | 52.065 / 51.561 |
| 03/113950775 | diagonal | 60 | 0.42052 / 0.58676 | 0.4723 / 0.76234 | 138.87 / 92.298 |
| 03/144642011 | diagonal | 60 | 0.5258 / 0.56236 | 0.54027 / 0.62458 | 126.83 / 135.5 |
| 03/174914611 | diagonal | 60 | 0.4678 / 0.55092 | 0.49586 / 0.63886 | 123.86 / 109.55 |
| 03/209240766 | diagonal | 60 | 0.78893 / 0.54669 | 0.84214 / 0.6135 | 59.6 / 135.51 |
| 03/237591941 | diagonal | 60 | 0.7034 / 0.70703 | 0.7925 / 0.86772 | 53.361 / 53.291 |
| 03/113950775 | huber | 60 | 0.39527 / 0.60969 | 0.43787 / 0.77527 | 143.33 / 89.752 |
| 03/144642011 | huber | 60 | 0.48988 / 0.59599 | 0.4843 / 0.64573 | 134.33 / 131.63 |
| 03/174914611 | huber | 60 | 0.35015 / 0.52152 | 0.3502 / 0.54023 | 140.62 / 123.61 |
| 03/209240766 | huber | 60 | 0.75191 / 0.53125 | 0.79786 / 0.56222 | 67.443 / 144.22 |
| 03/237591941 | huber | 60 | 0.73572 / 0.74818 | 0.80923 / 0.91947 | 51.165 / 41.579 |

### Discrete association hypotheses, outer-session predictions

| Hypothesis | Model | Mean held score | Held01 / 02 / 03 scores | All-data diagnostic K |
| --- | --- | --- | --- | --- |
| current | full | 0.55024 | 0.57426 / 0.50123 / 0.57524 | [[-9348.7 / -116.44], [-1350 / 8157.9]] |
| current | diagonal | 0.51797 | 0.47122 / 0.49668 / 0.58602 | [[-9335.5 / 0], [0 / 8274.8]] |
| current | huber | 0.55107 | 0.57826 / 0.50199 / 0.57296 | [[-9881.5 / -411.1], [-1396.4 / 8687.6]] |
| previous_interval | full | 0.66198 | 0.70926 / 0.6201 / 0.65657 | [[-10135 / -156.76], [-1515.8 / 9020.9]] |
| previous_interval | diagonal | 0.62077 | 0.57792 / 0.6127 / 0.6717 | [[-10117 / 0], [0 / 9149.3]] |
| previous_interval | huber | 0.65872 | 0.71506 / 0.61659 / 0.64449 | [[-11002 / -700.56], [-1627.7 / 10251]] |
| advanced_interval | full | 0.3869 | 0.39475 / 0.34741 / 0.41854 | [[-7948.4 / -53.55], [-1106.4 / 6772.9]] |
| advanced_interval | diagonal | 0.36389 | 0.3223 / 0.34523 / 0.42414 | [[-7942.2 / 0], [0 / 6868.9]] |
| advanced_interval | huber | 0.38566 | 0.39596 / 0.34409 / 0.41694 | [[-8594.3 / -292.32], [-1199.9 / 7355.1]] |
| endpoint_as_center | full | 0.622 | 0.65709 / 0.57749 / 0.63142 | [[-9972.9 / -123.93], [-1470.4 / 8834.4]] |
| endpoint_as_center | diagonal | 0.58349 | 0.53494 / 0.57149 / 0.64404 | [[-9959.2 / 0], [0 / 8959.4]] |
| endpoint_as_center | huber | 0.62219 | 0.66237 / 0.57804 / 0.62616 | [[-10629 / -532.64], [-1524.8 / 9560.4]] |
| midpoint_label_only | full | 0.55024 | 0.57426 / 0.50123 / 0.57524 | [[-9348.7 / -116.44], [-1350 / 8157.9]] |
| midpoint_label_only | diagonal | 0.51797 | 0.47122 / 0.49668 / 0.58602 | [[-9335.5 / 0], [0 / 8274.8]] |
| midpoint_label_only | huber | 0.55107 | 0.57826 / 0.50199 / 0.57296 | [[-9881.5 / -411.1], [-1396.4 / 8687.6]] |

The previous real FLOW interval improves prediction; the advanced interval worsens it. Half-period earlier improves less than the previous interval. Merely using midpoint labels changes nothing. Nested continuous-window selection at50–60 ms improves beyond the ordinary preceding≈40 ms window. These support earlier temporal association but do not identify a firmware off-by-one queue or exposure semantics.

### Coefficient changes and model complexity

| Lag ms | Model | All-data diagnostic K |
| --- | --- | --- |
| 0 | full | [[-9348.7 / -116.44], [-1350 / 8157.9]] |
| 0 | diagonal | [[-9335.5 / 0], [0 / 8274.8]] |
| 0 | huber | [[-9881.5 / -411.1], [-1396.4 / 8687.6]] |
| 50 | full | [[-10276 / -155.89], [-1536 / 9181.4]] |
| 50 | diagonal | [[-10260 / 0], [0 / 9310.1]] |
| 50 | huber | [[-11238 / -763.93], [-1690.1 / 10706]] |
| 60 | full | [[-10316 / -165.4], [-1550.5 / 9272.7]] |
| 60 | diagonal | [[-10299 / 0], [0 / 9401.2]] |
| 60 | huber | [[-11238 / -744.59], [-1698 / 10623]] |

These all-data matrices are descriptive refits after nested validation, not independently validated final firmware coefficients. They use all complete normal sessions and balanced full-model fitting, so they are NOT directly comparable to the earlier −9193/+9369 independent-column aggregate, which also included partial Roll sessions.

At60 ms full OLS gives k_x_pitch≈−165 and k_y_roll≈−1551. Huber gives approximately −745/−1698. The Y←Roll cross term does NOT approach zero under this timing hypothesis; the X←Pitch term is estimator-sensitive. The evidence does not establish near-diagonal mounting.

| Held session | Mean score advantage full−diagonal | Paired capture-bootstrap95% interval |
| --- | --- | --- |
| 01 | 0.13322 | 0.0057906 / 0.38375 |
| 02 | 0.0077822 | 0.0031019 / 0.013266 |
| 03 | -0.016679 | -0.034263 / -0.0011957 |

Paired intervals resample captures within each held session, with already selected models/lags fixed; they do not include lag-selection uncertainty or prove physical cross coupling. Advantage is not consistent across all sessions. The mean-score benefit in session01 is especially sensitive to its nearly single-axis capture and weak-channel R². No universal model winner or new matrix is declared READY.

## Final decision and one targeted test

**TIMING_MODEL_PROVISIONAL.** A repeatable earlier-window mismatch is supported by nested independent-session predictions. Physical delay remains unidentified because exposure timing, high-rate gyro history, filter phase response and hardware UART arrival timestamps were not recorded. The corrected accel/gyro clock inheritance is a real local reference defect, but the historical logs cannot attribute60 ms to it.

**ROTATION_MATRIX_PROVISIONAL.** The diagnostic60 ms full matrix is [[−10316.40, −165.40], [−1550.55, 9272.72]] counts/rad. It is not recommended for entry/save. No coefficient or timing shift is applied.

One optional targeted props-off timing test, not another calibration campaign: keep FLOW control disabled and use a single externally timestamped abrupt Roll start/stop (e.g. encoder/optical reference recorded on the same logic-analyzer clock as UART RX). Save the UART first/last-byte times and a firmware `flow_time_trace` dump immediately afterward. This distinguishes large host drain/publication delay from delay already present before UART arrival. If motion-to-wire delay remains, the packet protocol or exposure signal is still needed to separate internal filtering from exposure integration; the CLI trace alone cannot prove either. No arming or motor operation is needed.

## Files and verification

Runtime changes: `SensorManager.cpp`, `MotionEstimator.h` (separate gyro observation timestamp); `Control/FlowGyroWindow.h` (metadata only); new `FlowTimeTrace.h`, `SerialManager.cpp`, `Cli.h` (read-only trace). Tests: new `test/test_flow_velocity/time_association_tests.h` and runner. Offline: new `analyze_flow_timing.py`, `test_analyze_flow_timing.py`, `report_flow_timing.py`, this audit and `flow-timing-results.json`. Existing dirty files from earlier work were preserved.

| Check | Result |
| --- | --- |
| Full native suite | 392/392 PASS |
| New timing Python tests | 4/4 PASS |
| Existing batch / rotation / axis Python tests | 11/11, 12/12, 6/6 PASS |
| ESP32-S3 build | SUCCESS |
| Static RAM | 242504 / 327680 bytes |
| Flash | 1094437 / 6553600 bytes |
| Actual Xtensa Cli::execute frame | 912 / 1536 bytes |
| git diff --check | PASS; pre-existing line-ending warnings |
| Upload / settings save / motor activation | None |

Native regressions cover separate gyro/accel timestamps, exact history point boundaries, first-frame priming, irregular37/44 ms intervals, a missing-frame80 ms host interval, unreliable/delayed frame reprime, bounded trace overwrites and micros wrap. Existing UART delayed assembly/batch and gyro-window causal hold tests also pass. Python tests cover irregular overlap integration, missing coverage, discrete offsets, midpoint identity, robust/full/diagonal fitting, synthetic40 ms lag recovery and explicit outer-session isolation.

Logs: `.pio/flow-time-tests.log`, `.pio/flow-time-build.log`. Commands: `pio test -c test/all_native.ini -e native`, `pio run -e esp32s3`, Python tests and `tools/check_cli_stack.py`. PlatformIO needed its existing external cache lock; no upload command was used. Stack validation is the dispatcher frame, not total task stack. Build/native tests do not measure real scheduling overhead or physical sensor latency.

Reproduce offline:

```text
python tools/analyze_flow_timing.py <dataset-directory> --output docs/analysis/flow-timing-results.json
python tools/report_flow_timing.py docs/analysis/flow-timing-results.json docs/analysis/FLOW-TIMING-AUDIT.md
python tools/test_analyze_flow_timing.py
```