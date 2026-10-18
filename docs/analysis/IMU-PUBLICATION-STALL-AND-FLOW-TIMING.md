# IMU publication stall and FLOW timing audit ? 2026-10-16

> Follow-up (2026-10-17): [FLOW hover robustness](FLOW-HOVER-ROBUSTNESS.md) implements priority FLOW polling and bounded last-valid velocity retention. The not-implemented statements below describe the earlier audited build.

## Evidence and limits

The latest supplied BBL is `BTFL_BLACKBOX_LOG_20261016_212730.BBL` in Downloads.
It contains five Blackbox log headers; five matching CSV exports exist. All
exports declare debug mode 80, FLOW_ACTIVE_HEIGHT_DIAG. The unnumbered `.BBL.csv`
is the segment matching the reported flight: 11 activations and 11 deactivations,
7 for IMU and 4 for timing. CSV-observed active time is 1910769 us and its longest
interval is 481257 us; these observation times differ slightly from the exact
controller counters (1911790 / 481124 us). The other exports are separate segments
and are not combined into this flight. BBL headers were inspected; binary frames
were not independently decoded. CSV evidence is preserved in
`imu-publication-flight-evidence.json`.

The existing flight does NOT record accel acquisition, worker scheduling, accel
event drops, or exact parser subreasons. It cannot establish which of those
unobserved stages produced each historical 95 ms publication gap. Static audit
proves loss/starvation mechanisms in that path; the changes remove those mechanisms
and expose every remaining stage. A claim that the exact historical scheduler
stall is proven, or that flight performance is now verified, would exceed the data.

## Complete old IMU path and static findings

`gyroTask` on core 1, priority 24, receives timer notifications and calls
`Espfc::update(true)`. Each actual invocation increments gyroTimer.iteration.
SensorManager reads gyro, sends a gyro event when loopTimer syncs, then reads
accel on accelTimer.syncTo(gyroTimer). The timer uses integer modulo of gyro
iteration, not elapsed wall time or accel sequence. Model aligns accel rate to
an integer gyro divisor, capped at 500 Hz (800 Hz gyro gives 400 Hz accel / divisor
2 for a device supporting that rate). There is no 95 ms period in this condition.
Missed timer notifications coalesce, but healthy actual gyro read intervals bound
this particular acquisition opportunity gap. The ISR wake flag was also
uninitialized; it now starts at pdFALSE as required by the FreeRTOS API.

A successful accel update filters/calibrates state.accel, constructs a timestamped
sequence, and tries a nonblocking accel mailbox copy. Previously an accel event
was sent regardless of driver success or mailbox success. ESP32-S3 uses the atomic
control queue: 63 usable events, silent drop on full, gyro event sent first. A
queued event contains only a type, not its accel sequence or sample. With one gyro
and one accel event on an accel tick, a single free slot can be taken by gyro,
losing the accel notification. Stale queued events also refer to newer live data.

The other task, priority 1 on core 0, previously spun on that queue. Only a delivered
EVENT_ACCEL_READ called Fusion::update and publishMotionImu. Core 0 networking and
system tasks have higher priorities (up to WiFi priority 23). Thus core 1 can keep
reading gyro while fusion is starved, accumulates old events or loses accel events.
At 800 + 400 events/s, 63 queued events represent about 52.5 ms of undrained work.
This establishes a concrete loss path, not a proof that the queue was full in this
specific recording. A 95 ms interval is not a deterministic accel timer interval.

Fusion has no time-based 95 ms gate. accelActive and fusion mode control whether
its math runs. Mahony/Madgwick use a fixed configured accel-rate timestep; these
gains/timesteps remain unchanged. Old fusion read live state.accel on the other
core; publishMotionImu then independently re-read the accel mailbox, so its accel
sample could differ from the one fused. A busy accel mailbox caused an early
publication return. A busy output mailbox dropped the snapshot without retry.
The previous publication counter advanced before the output publish attempt;
therefore output contention alone does not explain a large gap in that counter.

MotionEstimator predicts only new accepted accel sequences. Duplicate sequences
do not advance the accepted timestamp. Soft-invalid retention cannot help when
no publication arrives for 95 ms: the accepted sample still expires at 50 ms.
This behavior and its exact boundary remain unchanged.

ToF/I2C runs on the gyro/read owner, after due accel acquisition. It performs at
most one bus operation per invocation. Existing address-0x29 transaction deadlines
are 2 ms; timeout/bus failure handling and ToF retention are unchanged. A blocking
operation there can delay subsequent gyro AND accel acquisition, and stage gaps
will show that. It cannot by itself explain an uninterrupted 1.25 ms direct gyro
stream simultaneous with a 95 ms core-0 publication absence. No new bus thread,
ToF setting, bus retry, or freshness extension was added.

## Implemented source changes

* The successful accel mailbox sequence itself is the persistent fusion work
  notification. No accel event is sent to the lossy control queue. The worker
  checks that latest snapshot after control work and when the queue is empty.
  A full control queue therefore cannot erase fusion work. Coalesced accel
  sequences are counted explicitly; missing samples are not replayed/fabricated.
* Fusion consumes the exact coherent accel snapshot subsequently published with
  attitude. Its accel argument is copied into Fusion-owned storage before math;
  it no longer samples a concurrently changing live accel vector. Legacy update()
  still forwards state.accel for existing standalone callers.
* One new accel sequence is fused once. A busy output mailbox retains that exact
  prepared snapshot for another nonblocking publish attempt. Retries do not run
  fusion again and do not refresh the accel timestamp or sequence. Input, pending,
  and just-computed results at age >=50000 us are rejected. A worker preempted
  during fusion cannot emit an aged result as a fresh publication.
* The ESP32 multicore worker is now priority 24, above core-0 networking, and waits
  for a task notification between work bursts. The gyro task notifies it after
  each completed main iteration. Each wake has an explicit budget of at most 64
  service calls; there is no unbounded higher-priority drain/spin loop. Pending
  work gets another opportunity at the next gyro notification. Existing 8192-byte
  task stack sizes, gyro/control math and event queue capacity are unchanged.
* MPU6050-family, BMI160 and LSM6DSO accel reads previously ignored bus byte counts
  and returned success even on failed/short reads. Their accel methods now return
  failure before touching the output vector unless all six bytes were read.
  Gyro read methods and the direct FLOW gyro producer are unchanged. SPI byte-count
  success still cannot prove a physically connected/healthy sensor.

These changes remove an actual notification-loss path, prevent ordinary lower
priority worker starvation, and make snapshot publication coherent/retriable.
They do not promise scheduling across disabled interrupts, arbitrary blocking
code or hardware bus faults. Those cases remain failures with stage evidence.
No ToF retention, gyro history, gains, K, FLOW scale, yaw trim, freshness bounds,
rotation equations, height thresholds, storage layout or FLOW timing behavior
was changed by this task.

## Existing status command additions

Use `flow_gyro_coverage_status` disarmed. No new Blackbox mode was added.
`imu_pipeline_<stage>_count` lines also give `max_interval_us` and `age_us`:

| Stage | Meaning |
| --- | --- |
| accel_due | Scheduled accel acquisition opportunities |
| accel_read_success | Successful driver update completion |
| accel_notification | Successful persistent accel mailbox publication |
| worker_visit | Core-0 worker service opportunities |
| fusion_service | Fusion pipeline polls (including no-work checks) |
| fusion_update_attempt / fusion_update_done | New-sequence fusion start / completion |
| imu_publish_attempt | Actual output mailbox write attempts, including retries |
| imu_publish_success | Successful output mailbox copies |
| imu_publish_valid_success | Successful copies with valid finite supported IMU data |
| imu_accepted | MotionEstimator accepted IMU updates |

Skip counters separately identify accel inactive, driver failure, accel mailbox
publish busy, fusion input mailbox busy, no sample, duplicate sequence, stale
accel, invalid accel, coalesced accel sequences, accel disabled, fusion NONE,
unsupported fusion mode, output mailbox busy, pending/result expiry, invalid
publication, and unavailable pending storage. Duplicate/no-sample poll counts are
normal no-work reasons, not physical sample failures. Coalesced counts are missed
sequence numbers, not extra fusion attempts. Gyro queue full observations are
observations before send, not an exact drop count (the consumer can free a slot).
Output success and accepted counters distinguish publishing invalid/duplicate
samples from genuinely keeping the estimator fresh. Old publication/accepted
counters remain available; accel_mailbox_read_misses now counts busy coherent-input
reads rather than a second read during publication.

A long accel_due interval implicates acquisition scheduling; a healthy due stage
with read failures implicates the driver/bus. Successful read with missing
notification implicates input mailbox copies. Healthy notification with a long
worker/fusion gap implicates worker scheduling/work. Healthy fusion with missing
output success and busy/expiry counters implicates output transport. Healthy
output but missing accepted updates implicates stale/invalid/duplicate snapshots.
Stage age exposes an ongoing stall before a next event updates its lifetime max.
Atomic fields are individual snapshots, not a simultaneous transaction.

New diagnostics storage and the pending publication buffer have checked, fixed
lifetime nothrow allocations. There is no allocation/reallocation in a sampling
or worker call. Missing diagnostics storage reports
imu_pipeline_diagnostics_allocated=0 without changing control behavior. Missing
pending storage prevents publication, increments imu_publish_storage_unavailable
when diagnostics exist, and lets normal 50 ms invalidation apply. Existing ToF and
gyro/history allocations were not changed.

## FLOW timing: exact predicate and flight result

The estimator assigns `flow_timing` for:

`!measurementValid || !timingValid || dt < 0.005 || dt > 0.12`.

Here measurementValid requires the decoded packet valid and younger than 250 ms.
Production callbacks only receive complete valid packets and pass the packet's
own timestamp as now, so that age is zero in this path. frameTimingValid requires
current parser timingReliable, measurementValid, a usable preceding endpoint,
and an elapsed interval >=5000 us and <250000 us. The final velocity check also
enforces the unchanged 120 ms maximum. A duplicate sequence returns before this
path; malformed framing affects subsequent parser reliability.

Parser timingReliable is exactly:

`isolated && errors == previous_errors && assemblyUs <= 5000`.

isolated is false while draining a backlog detected from available()>14 bytes.
The error boundary tracks invalidFrames + headerErrors. Assembly is host poll
time from the first observed byte, not physical exposure time. All bytes consumed
in one update call share that call's timestamp.

The matched flight contains these isolated parser-unreliable episodes:

| First rejected sequence | First observed failure time (us) | Observed interval from previous sequence (us) | Following sequence |
| --- | --- | --- | --- |
| 256 | 8635067 | 43677 | 257 timing; 258 priming; 259 recovered |
| 261 | 8836300 | 44908 | 262 timing; 263 priming; 264 recovered |
| 301 | 10435069 | 42490 | 302 timing; 303 priming; 304 recovered |
| 316 | 11035075 | 43761 | 317 timing; 318 priming; 319 estimator recovered (disarmed) |

Before each first rejection the preceding endpoint was usable and the observed
sequence is contiguous. Measurement validity is guaranteed by this production
callback, and the intervals are far from both dt thresholds. The first rejection
is therefore parser timingReliable=false. That sets _haveFlowTime=false, rejecting
the following boundary. The following parser frame is reliable again: otherwise
the third frame could not become a valid-timing priming frame. Thus these are four
isolated parser-reliability failures, not >120 ms missing FLOW packets. The CSV
cannot distinguish their backlog/error/assembly subreasons because mode 80 does
not encode those fields. This is a specific limit of the recorded evidence.

A structural slow-assembly candidate exists: SerialManager rotates five ESP32-S3
ports (USB, UART0/1/2, soft/WiFi), one per gyro iteration, even for unconfigured
slots. At a 1250 us main interval, the nominal FLOW-port revisit is 6250 us, already
larger than the 5000 us assembly limit. A packet split between visits can therefore
fail timing with a perfectly ordinary 40 ms sequence cadence. This is a static
cadence conflict, not proof of which subreason applied to each historical frame.
No polling order, parser rule or threshold was changed here.

The existing status command now reports parser unreliable/backlog/error-boundary/
delayed-assembly counts and last rejected time/mask: bit 0 backlog, bit 1 changed
parser errors, bit 2 assembly >5000 us. Estimator timing diagnostics separately
count parser-unreliable, invalid measurement, missing previous boundary, and
out-of-5?120ms intervals. Its latched failure mask uses those four bits in that
order, with timestamp and elapsed time. These additions are observational only.

## Evaluation of bounded last-valid velocity (NOT implemented)

Retaining the last accepted velocity inside its existing 120 ms freshness bound
is a plausible separate change for isolated parser failures, provided every
independent IMU/height/gyro/receiver/attitude/pilot gate stays active. Rejected
packets must not refresh accepted velocity age/sequence, update velocity filters,
create a rotation integral, or trigger duplicate PI integration. Recovery must
use trustworthy endpoints; it must not pretend a discarded interval was usable.

Retention alone does not guarantee uninterrupted control with current recovery:
these episodes reject two timing frames and then prime a third. Fourth-frame
recovery is about 160 ms after the last good velocity, exceeding 120 ms. Avoiding
unnecessary filter resets might permit third-frame recovery, but even that occurs
about 125 ms after the last good frame in the first episode (others about 118 ms).
Those cases still must expire at 120 ms. Any future retention implementation must
address accepted-versus-observed frame bookkeeping separately and must not extend
this limit. No velocity retention was implemented in this task.

## Hardware acceptance procedure (manual; no flash performed)

After separately installing/reviewing the build, preserve the current settings.
Wait for gyro calibration and startup settling. Save disarmed baselines from
`flow_gyro_coverage_status`, `flow_active_gate_status` and `tof_height_diag_status`.
Repeat the established short flight using the existing mode 80, land/disarm, and
collect the same status commands before reboot. Compare deltas and Blackbox
transition times; do not interpret lifetime maxima as synchronized events.

Require valid diagnostics allocation, no pending-storage faults, no accel read
failures, no output expiry, and no >50000 us successful-valid-publication or
accepted-update gap while the relevant stages are healthy. Use per-stage counts,
max intervals, ages and skip reasons to attribute any remaining gap. Coalescing
must be explained by worker load; no hidden duplicated integration is acceptable.
Check worker scheduling and radio/serial operation under the actual workload:
changing task priority is compiled/tested but not a hardware scheduling guarantee.
Continue checking direct gyro drops/gaps, ToF retention and unchanged 50/150 ms
expiry behavior. For any new flow_timing failure, collect the new parser mask and
estimator mask to assign the exact parser subreason without another debug mode.

## Verification

`pio test -c test/all_native.ini -e native`

`pio run -e esp32s3`

Logs: `.pio/imu-publication-native.log`, `.pio/imu-publication-build.log`.
Native tests cover a permanently full legacy event queue with uninterrupted direct
publication, exact accel sequence/timestamp association, nonblocking mailbox
retries without re-fusion, 50 ms pending/stale input/result expiry, coalescing,
invalid accel, micros wrap, the real Mahony/Madgwick coherent-input path, actual
MPU/BMI/LSM short-read failures, parser subreason flags at normal frame cadence,
and unchanged timing ? timing ? priming ? recovery behavior. Existing direct gyro,
50 ms IMU freshness, ToF retention, live PI, DIRECT, calibration and storage tests
remain in the full suite. Native tests do not execute FreeRTOS priority scheduling
or prove hardware bus timing.

Final results: 459/459 native cases passed across 15 groups; ESP32-S3 build passed.
The actual Xtensa Cli::execute frame remains 912 bytes (1536-byte check budget).
`git diff --check` passed. No flash, settings save, or motor action was performed.
Hardware confirmation of publication cadence and worker/radio scheduling remains
pending; the former 95 ms event cannot be attributed to a single historical
stage from mode 80 alone.
