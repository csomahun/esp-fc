# FLOW gyro coverage audit (2026-10-16)

Subsequent transport fix: [producer-fed gyro history](FLOW-GYRO-PRODUCER-HISTORY.md).
The audit below describes the pre-fix mailbox-fed history. The new FIFO retains
the diagnostic layout and appends failure code 10 (`producer_queue_overflow`)
and FIFO counters; its final build measurements are in the linked report.
The later [direct-gyro producer](FLOW-GYRO-DIRECT-PRODUCER.md) further decouples
history from fusion. It adds debug[6] bit15 as the direct-source flag; decode
the raw window reason with `(uint16(debug[6]) >> 8) & 0x7f`.


## Audit before implementation

The reported flight proportions (fresh FLOW ~100%, reliable timing96..100%,
gyro coverage60..70%) do not identify which gyro gate failed. No flight file
was provided for this task; this audit follows current production code.

`SensorManager::publishMotionImu` runs after fusion, not after every gyro read.
It copies filtered/aligned gyro with Euler/quaternion attitude, retains the
accelerometer timestamp/sequence, and adds a separate gyro-copy `micros()`.
The configured accel cadence is clock-aligned to min(500 Hz, device maximum),
not necessarily the nominal gyro rate. SerialManager reads a latest-value IMU
mailbox once near the start of its visit. MotionEstimator::predict ignores
repeated accel sequence values. Intermediate publications may therefore be
overwritten or a mailbox copy may fail; there is no FIFO of all conversions.
The copy timestamp is neither physical conversion time nor filter-delay removal.

In multicore operation gyro/accel reads and serial processing share the main
task; fusion, controller, mixer and Blackbox run from the other task's events.
Fusion may publish after the main task's read. Serial handling and I2C/other
sensor work can delay later visits. SerialManager predicts before draining FLOW,
so the latest consumed gyro can precede the FLOW endpoint by scheduling delay.
These are possible mechanisms, not evidence that any one caused the flight loss.

FlowUart stamps a whole drain with one host poll timestamp. FLOW interval starts
at the previous usable host endpoint and ends at the current endpoint; no optical
exposure timestamp exists. Rejected timing forces priming on the next frame.
Current source has MotionEstimator::FRESH_US=250000, independent control cache
timeout120000 and gyro-window maximum120000 us. This task preserves those values;
an interval accepted by an outer timing check can still exceed the window limit.

FlowGyroWindow stores192 timestamped rates. Duplicate timestamps are ignored;
backward timestamp order clears history before inserting the new point. Invalid
IMU clears history; the estimator uses accel timestamp age<50000 us for IMU
freshness. History uses gyroTimestampUs where present, legacy timestamp otherwise.
Normal ring replacement discards oldest points; it is not itself a failure if
the requested interval is still represented. Rate-dependent span is192 points,
not a fixed duration.

Integration uses causal zero-order hold, an anchor at/before interval start,
duration1..120000 us, full consecutive gaps<=10000 us and terminal hold<=5000 us.
If a future point brackets the endpoint, the full predecessor-to-next-point gap
is checked before endpoint clipping and tail checking. Thus a lookahead gap can
reject even when the endpoint tail alone is small. No future rate is applied
backward. Partial Result values may exist on rejection and are not valid coverage.
Existing Result reports covered duration/tail/points but not the rejection branch,
history loss, full-gap statistics or publication/consumption scheduling gaps.

Planned changes are diagnostic only: preserve Result layout/integral arithmetic,
history policy and all gates; add reasoned metadata, bounded counters, an appended
Blackbox mode and a read-only cached CLI report. No calibration, gain, DIRECT or
yaw-trim behavior change is intended.

The ESP32-S3 uses the atomic event queue (63 usable entries). Queue::send
returns without enqueueing when full; there is no per-event drop counter.
Queued fusion events read the latest accel snapshot, not an event-specific
sensor record. Multiple delayed events can therefore publish the same accel
sequence. This task measures publication and consumption effects, but does not
claim to identify event-queue loss from those measurements alone.

## Implemented observations

`FlowGyroWindow::Result` and all numerical integration/acceptance behavior remain
unchanged. A separate optional Diagnostics output reports the exact failing
branch and a bounded metadata pass over at most192 history entries. It records
oldest/newest/fill/capacity, start margin, all adjacent spacing pairs overlapping
the requested interval, endpoint tail, actual nonzero integrated contributions,
and lifetime insert/duplicate/overwrite/order/reset counters. Optional metadata
does not affect the integral; existing causal/partition/wrap tests still run.

Normal overwrites are recorded but do not mark coverage invalid. Code7 requires
an unavailable start anchor inside the history epoch that has actually lost
old points. An interval predating even the first point remains HISTORY_LATE.
A reversal still clears history as before; if that reset prevents anchoring the
requested interval, code6 identifies it. A recovered valid interval reports OK
even when the lifetime ordering/overwrite counters remain nonzero.

The endpoint tail is end minus the newest history timestamp at/before end. It
is measured even when the integrator exits early, unlike the old Result.tail
which may still be zero. A future-only history has tail_known=false. Mean/min/max
spacing includes an anchor pair crossing start and a pair bracketing the end;
it excludes unrelated earlier/later pairs. Largest gap includes later gaps after
the first failed pair. Zero spacing_pairs means no spacing estimate, not a
measured zero period. `used_samples` counts only points that actually contributed
nonzero integrated duration, including on a partial failure. `points_inside_window`
counts timestamps in (start,end], which is a different quantity.

SensorManager adds publication metadata to existing IMU snapshots: copy attempts,
first/last copy timestamps, last/max interval, accumulated elapsed time, failed
IMU mailbox publishes and failed accel mailbox reads. These counters are owned
by the publisher and observed on the next successful publication. Mean rate is
copy attempts over observed elapsed time, **not hardware conversion rate**; fewer
than two attempts means unavailable. Elapsed time accumulation handles micros
wrap. A continuously blocked mailbox cannot report its newest counters until
communication resumes.

MotionEstimator counts predict calls, duplicate accel sequences, accepted/invalid
IMU updates, max call/accepted-update spacing, and unobserved publication numbers.
Unobserved publications can include overwritten snapshots and failed publishes;
do not add that count to publish drops as independent losses. Legacy/test IMU
producers with no publication metadata report count0 (unavailable).
SerialManager records visit gaps and failed IMU mailbox reads and copies the
existing sensor-read maximum gap. IMU validity still uses the original accel
timestamp, while the history still uses the separate gyro-copy timestamp.

Every distinct FLOW frame captures the window result, raw preceding endpoint
delta, effective integration interval, IMU age, timing/validity and host
publication-observation delay. Counters record one primary reason per frame,
including OK; the raw window reason is retained separately. Duplicate FLOW
sequences do not increment them. Last non-OK reason/time/gap/tail survive later
good frames. Diagnostic counters survive ordinary history clears, and reset
with boot/object initialization; no diagnostic reset or write command is added.

These snapshots use the existing FLOW input/control telemetry mailboxes. Blackbox
reads the controller-owned copy and CLI reads the serial-owned cached copy. No
serial text is emitted while handling sensors, frames or control updates. The
extra bounded pass/copies/counters add work; build results do not establish its
real scheduling overhead. Calibration/settings/EEPROM layout are unchanged.

## Blackbox FLOW_GYRO_COVERAGE_DIAG

Appended after TOF_HEIGHT_DIAG in both enums and the CLI name table. Existing
mode numbers and layouts are retained.

| Field | Meaning |
| --- | --- |
| debug[0] | Effective requested FLOW/gyro interval duration us /100, truncated |
| debug[1] | Actually integrated covered duration us /100, truncated |
| debug[2] | Largest full consecutive gyro spacing overlapping interval, us |
| debug[3] | Endpoint tail us; -1 if no point at/before endpoint |
| debug[4] | Gyro history points that actually contributed nonzero duration |
| debug[5] | Signed (interval start - oldest history timestamp) us /100; negative means oldest is too late; -32768 if no history |
| debug[6] | Low byte primary failure code; high byte raw window failure code |
| debug[7] | Flags below, reinterpret as unsigned16 |

Numeric fields saturate to signed16. In particular a gap/tail above32767 us is
clipped; full values remain in CLI snapshots and the latest failure fields.
During priming the effective interval can be zero; CLI raw_dt_us preserves the
previous timestamp difference, meaningful as an interval only with a known
previous boundary. Source snapshot is from the latest FLOW frame; repeating
rows at faster logging cadence are not independent coverage trials.

| Code | Meaning |
| --- | --- |
| 0 | Coverage OK |
| 1 | First frame or reprime: no usable previous FLOW boundary |
| 2 | No gyro history |
| 3 | History begins too late; no anchor at/before start |
| 4 | Full internal/bracketing gyro gap >10000 us |
| 5 | Terminal last-value hold >5000 us |
| 6 | Timestamp reversal/order reset prevents coverage, or inconsistent cursor ordering |
| 7 | Required history overwritten by the ring |
| 8 | FLOW measurement/timing invalid or effective duration zero/>120000 us |
| 9 | IMU invalid/stale; raw window also uses this after an invalid-IMU history clear |

Primary priority: invalid measurement/parser reliability ->8; missing previous
boundary ->1; invalid timing/duration ->8; invalid IMU ->9; otherwise raw window
reason. The high byte explains the integrator independently. Example: low9/high5
means stale IMU and an excessive tail coexist. These codes do not modify control
decisions. Code1 is FLOW interval priming, not the velocity low-pass/controller
activation priming which can occur with valid gyro coverage.

| Bit | Meaning when set |
| --- | --- |
| 0 | Combined gyro coverage valid (integral valid AND IMU valid AND FLOW timing valid) |
| 1 | Existing FLOW frameTimingValid |
| 2 | Existing estimator IMU valid at frame |
| 3 | Previous usable FLOW boundary exists |
| 4 | History nonempty |
| 5 | Oldest history point at/before requested start |
| 6 | Endpoint tail known and <=5000 us |
| 7 | No measured overlapping gap exceeds10000 us (check history/pair availability too) |
| 8 | History currently full (not itself a failure) |
| 9 | At least one lifetime ring overwrite (not itself a failure) |
| 10 | At least one lifetime timestamp-order error (not necessarily current failure) |
| 11 | Latest IMU sample supplies separate gyro-copy clock |
| 12 | Parser timingReliable for this FLOW packet |
| 13 | Existing FLOW measurementValid |
| 14 | Raw gyro-window integral valid, before IMU/FLOW gates |
| 15 | No FLOW observation yet, or recorded FLOW age >=120 ms at log/query |

Bits0..14 describe the recorded frame, not new measurements at each log row.
Check bit15 before treating them as live. All unsigned timestamp differences
use modular microseconds; signed ordering assumes nearby timestamps, as before.

## flow_gyro_coverage_status

Read-only, disarmed and ARM switch off. Reports current recorded primary/window
reasons, last non-OK reason and time, last failure largest gap/tail; requested
start/end/previous timestamps, effective/raw dt, host parser-to-publication
observation delay; samples/covered/tail and spacing min/max/mean; history oldest,
newest, signed start margin, fill/capacity; history events and max insertion gap;
publication/copy-loss statistics; predict/serial/accepted-update maxima and sensor
read maximum; and one counter for each primary reason (frames_*).

Window statistics and IMU age refer to the last FLOW frame. Publication and
serial/predict counters describe the latest consumed snapshots; they may be newer
than that frame. The printed frame/serial ages expose stale observations. A
last-failure tail of0 is not a measured zero if that failed window had no history.
For long delays, full timestamps/counters complement the clipped debug channels.

Maxima/counters include startup and CLI activity. Capture pre-flight and
post-flight status without rebooting between them and compare deltas. Maxima
already set by slow CLI traffic cannot reveal a smaller later delay; use the
flight's per-window Blackbox gaps and tails. Event-queue losses are not separately
counted. Physical sensor timing, filter phase delay, electrical faults and which
task caused a gap cannot be inferred from a rejection code alone.

## Interpretation of the next flight

| Evidence | Supported interpretation |
| --- | --- |
| Code4, debug[2]>10000 | Internal or endpoint-bracketing gap violates the existing rule |
| Code5, debug[3]>5000 | Latest available gyro is too old for the FLOW endpoint |
| Code2/3, empty history or negative margin | Missing/late history anchor; inspect clears and IMU events |
| Code7, negative margin and overwrite evidence | Ring discarded the required anchor; ordinary full-ring flag alone is not this failure |
| Code6, order counter increase | Backward timestamp caused loss of usable history; micros wrap tests distinguish ordinary wrap |
| Low9, large IMU age/invalid-update count | IMU publication invalid/stale is a separate gate, even if the raw window is valid |
| Low1 after unreliable frame | Intentional reprime, not proof of a gyro drop |
| Large publication gaps, small consumer visit gaps | Missing/delayed publisher observations are supported |
| Regular publications, skipped publication numbers / large serial gaps | Consumption/mailbox scheduling is implicated; exact event-queue loss remains unknown |
| Small internal gaps, repeated long tail | Endpoint association/last-consumed-sample age is the immediate rejection cause |

The flight proportions alone do not justify changing10 ms/5 ms limits, adding
interpolation or relaxing IMU validity. This change identifies the active gate;
no such behavior change or gain tuning was made. Kp1.0 and all other supplied
settings remain untouched.

## Regression coverage

Six new tests supplement existing exact partition, causal future-value, wrap,
FLOW timing/reprime, gyro/accel clock and controller-invalidity regressions:

| New test | Coverage |
| --- | --- |
| gyro_coverage_window_failure_reasons_and_boundaries | No history, late anchor, 5000/5001 tail, 10000/10001 gap, zero/reversed/too-long FLOW dt and future endpoint brackets |
| gyro_coverage_history_overwrite_order_and_wrap | Actual lost anchor vs ordinary full ring vs request predating history; duplicates, reversal, recovery, nonfinite clear and micros wrap |
| gyro_coverage_spacing_and_integral_identity | Analytic min/max/sum/count, actual contributing count, metadata-on/off numerical identity and largest gap beyond first rejection |
| gyro_coverage_estimator_priming_stale_and_counters | Production onFlow first/reprime, parser timing failure, tail, stale IMU, long/short interval and duplicate-frame counter protection |
| gyro_coverage_publication_consumption_and_update_gaps | Publication elapsed-time wrap, duplicate accel sequence despite newer gyro timestamp, skipped publication observations, invalid IMU clear and serial gap/read misses |
| gyro_coverage_encoding_cli_and_snapshot | Units, reason packing, saturation, no-frame/stale flags, exact status fields, nonmutation and controller snapshot transport |

The initial targeted run exposed a test comparing C++ struct padding after
assignment; the test now compares all printed diagnostic values instead.
Nonmutation checks still compare the same object's bytes before/after formatting.
No production control change was needed to resolve that test failure.

## One short flight test (not executed)

After separately installing the new firmware, remain disarmed with ARM off.
Record configuration and baseline status, change only the debug mode:

```text
build_info
dump
flow_gyro_coverage_status
set debug_mode FLOW_GYRO_COVERAGE_DIAG
save
reboot
get debug_mode
flow_gyro_coverage_status
```

The normal save commits the entire configuration. Keep flow scales, K matrix,
bias, Kp/Ki, DIRECT/PI selection, yaw trim and all sensor limits as they were.
Confirm the existing Blackbox storage/logger works. Conduct one short flight
using the established manual-control procedure; no new controller enable or
gain command is prescribed. Preserve the complete Blackbox file.

After landing/disarming, before any reboot:

```text
flow_gyro_coverage_status
hover_timing_status
```

Save both outputs with the flight log. Use code/flag distribution in the actual
flight segment and counter differences from the post-reboot baseline; do not
count repeated Blackbox rows as distinct FLOW samples. No hardware upload,
settings command, arming or motor operation was performed by this task.

## Verification

| Check | Result |
| --- | --- |
| Full native suite | 426/426 PASS across 15 groups |
| FLOW velocity group, including six new diagnostic tests | 67/67 PASS |
| FLOW hold group | 116/116 PASS |
| Remaining 13 native groups | 243/243 PASS |
| ESP32-S3 release build | SUCCESS |
| Static RAM | 248840 / 327680 bytes (+2464 against preceding ToF build) |
| Flash | 1116173 / 6553600 bytes (+5348) |
| Actual Xtensa Cli::execute frame | 912 / 1536 bytes |
| git diff --check | PASS |
| Hardware upload / settings save / motor operation | None |

Other measured Xtensa frames: SerialManager::update 1440 bytes,
FlowHold::update 1456 bytes, FlowGyroWindow::integrate 192 bytes and
MotionEstimator::onFlow 240 bytes. These are individual function frames, not
complete nested task-stack measurements. Build tests do not measure physical
flight scheduling overhead.

Logs: `.pio/flow-gyro-diag-tests.log`, `.pio/flow-gyro-diag-build.log`.
Commands: `pio test -c test/all_native.ini -e native`, `pio run -e esp32s3`,
`tools/check_cli_stack.py` against the resulting Xtensa ELF and `git diff --check`.

Implementation touches FlowGyroWindow, the new FlowGyroCoverageDiagnostics
header, MotionEstimator, SensorManager, SerialManager, FlowHold diagnostic
snapshots, the append-only debug enums/name table, Blackbox output and CLI.
The six new tests are in `test/test_flow_velocity/gyro_coverage_diag_tests.h`.
Existing unrelated working-tree changes were preserved.

The diagnostic implementation is verified; the physical flight root cause is
still unassigned pending a flight log with these fields. No coverage threshold,
integration policy, FLOW scale, rotation matrix, bias, PI gain, DIRECT behavior
or yaw trim was changed. In particular, the 10 ms internal-gap and 5 ms terminal
extension limits remain unchanged.
