> Superseded producer wiring: see [direct gyro producer](FLOW-GYRO-DIRECT-PRODUCER.md). The FIFO and consumer behavior described here remain applicable; fusion no longer feeds the FIFO.

# Producer-fed FLOW gyro history (2026-10-16)

Subsequent change: [direct gyro producer](FLOW-GYRO-DIRECT-PRODUCER.md) moves
production from fusion to the driver-read path. The architecture and measurements
below describe the preceding fusion-fed implementation.


## Scope and old path

This changes gyro transport for FLOW integration, not its equations or validity
limits. FLOW scales, rotation matrix, bias, PI gains, yaw trim, ToF settings and
DIRECT controller calculations are unchanged. No hardware was flashed.

Previously, fusion published a latest-value IMU mailbox. SerialManager read that
mailbox and MotionEstimator::predict inserted one gyro observation only when the
accelerometer sequence changed. Intermediate publications could disappear before
serial consumption, and repeated accel sequences suppressed newer gyro-copy times.
The integral therefore depended on serial polling rather than all publications.

The reported flights motivate this change; no new flight was performed here and
successful builds do not prove the flight coverage or controller activity recovered.

## New ownership and synchronization

SensorManager::publishMotionImu now enqueues every constructed fusion publication
in a separate FlowGyroQueue, before attempting the existing latest-value mailbox
publish. A mailbox publish failure no longer loses that gyro record. The timestamp
is the same gyro-copy micros() observation as before. Records carry Roll/Pitch
rad/s, timestamp and transport-loss epoch. Invalid publications carry an explicit
nonfinite Roll marker, checked before adding to history; no invalid rate is
integrated. Producer validity mirrors the existing finite accel/gyro/Euler,
quaternion magnitude (0.5,1.5), fusion validity and accel age <50 ms predicate.

On ESP32-S3, EVENT_ACCEL_READ fusion is the sole producer on updateOther. On the
single-core path, updateDelayed is the sole producer instead; these paths are
compile-time alternatives. SerialManager is the sole consumer. The queue and
history are separate: only the consumer modifies the existing 192-point
FlowGyroWindow. No cross-core mutation or lock is added to that history.

The SPSC queue uses lock-free uint32 atomics (compile-time requirement). Producer
writes a free slot, then release-publishes its write index. Consumer acquire-loads
that index, copies the slot, then release-publishes the read index. Producer
acquire-loads the read index before reuse. Single-owner counters use load/store,
not compare/exchange retry loops. There is no allocation, mutex, waiting, retry,
serial printing or loop in the producer. Indices must never be reset while running.

SerialManager enables producer-fed history before predict, drains after IMU
prediction on each visit, and drains again immediately before onFlow. Each drain
consumes at most 32 records, stopping at a timestamp later than its endpoint.
Future publications remain queued; they cannot invalidate an earlier interval
or supply a future rate backward. Legacy standalone estimator producers retain
predict-fed history, so existing tests/tools do not require an artificial queue.
Runtime never inserts gyro through both paths.

The latest-value mailbox still supplies attitude, acceleration and existing IMU
validity. Invalid predict observations still invalidate the estimator as before.
Every queued invalid publication independently clears gyro history even if the
mailbox consumer missed it or its accel sequence repeated. A later healthy mailbox
snapshot cannot hide the missing/invalid history interval.

## Bounds and failures

Capacity is 32 publications (about 64 ms at 500 Hz, not a fixed guaranteed time).
The first 256-entry design exceeded this target's static DRAM linker segment;
the final compact queue fits without reducing the existing 192-point history.
The queue is drained per serial visit, not just at the approximately 25 Hz FLOW
rate. A scheduler stall longer than capacity can still lose data and is visible.

On full queue, producer drops the new record, increments a release-published loss
epoch, and returns immediately. Consumer clears history when observing a changed
epoch, discards queued records from older epochs, and only builds post-loss
history. It also checks loss after draining, so a dropped trailing invalid record
cannot leave apparently valid prior history. New records carry their loss epoch
to preserve this boundary across concurrent production and endpoint-limited drains.
Recovery requires a new start anchor and ordinary full coverage; no gap is bridged
or synthesized. A concurrent loss observed after a particular drain is handled on
the next drain. All indices/counters wrap as uint32; timestamp ordering uses the
existing signed modular differences and assumes nearby timestamps (<2^31 us).

Existing gap <=10000 us, tail <=5000 us, duration <=120000 us and causal ZOH
arithmetic are unchanged. Duplicate timestamps remain ignored and reversal still
clears history. Normal history replacement is not queue overflow. Queue loss adds
reason code 10, producer_queue_overflow, after existing codes 0..9; debug packing
is unchanged. A recovered complete interval reports OK despite lifetime loss counts.

This preserves every constructed fusion publication under normal nonoverflowing
operation, not every physical gyro conversion. An accel mailbox read miss prevents
a publication and remains counted by existing diagnostics. Dropped sensor events,
delayed fusion, invalid/stale IMU, sensor/filter latency and scheduler gaps upstream
of this queue are not repaired. The new queue cannot justify relaxing their gates.

## Diagnostics and cost

flow_gyro_coverage_status retains all prior fields and appends:

- gyro_fifo_produced: inserted + dropped attempts;
- inserted: successful FIFO inserts, including invalid markers;
- dropped: full-queue losses;
- consumed: dequeued records, including deliberately discarded pre-loss records;
- fill / capacity: pending records / 32;
- max_consumer_lag_us: largest endpoint-minus-copy-time among processed records;
- loss_resets: observed transport loss boundaries;
- discarded_before_loss: queued records discarded to avoid bridging a loss.

Produced/consumed are derived from indices instead of storing redundant counters.
Counters wrap and concurrent producer observations are not a transactional snapshot.
Counters are transported through existing diagnostic telemetry; they refer to the
last serial consumption snapshot. Lag is transport/observation age, not physical
sensor latency. Startup and CLI stalls contribute; compare baseline deltas.

The queue uses 32 x 16-byte slots plus three 4-byte atomic counters = 524 bytes.
There is no heap allocation. Additional compact telemetry counters are copied by
the existing mailboxes. Producer work is constant; consumer work is bounded by 32
records per drain. Existing bounded history integration and metadata scans remain.
No measured CPU utilization or task high-water result is claimed by host tests.

## Hardware validation after separate installation

Disarmed, retain existing settings and record:

```text
build_info
dump
set debug_mode FLOW_GYRO_COVERAGE_DIAG
save
reboot
get debug_mode
flow_gyro_coverage_status
flow_active_gate_status
```

Save commits the entire configuration. Before flight, perform the existing
props-off motion check and inspect status: producer/insert/consumer counters must
advance, internal gaps and tail must respect the unchanged limits, and there must
be no unexplained increasing overflow/order/invalid-IMU counts. No calibration or
gain change is part of this test. CLI output itself can cause a queue overflow;
retain a fresh baseline after output has finished and distinguish it from flight.

Record one short flight using the established manual-control procedure and retain
the complete Blackbox file. After landing/disarming, before reboot:

```text
flow_gyro_coverage_status
flow_active_gate_status
tof_height_diag_status
```

Compare distinct FLOW frames in the armed flight segment: primary/raw coverage
codes, full gaps, tails and actual covered duration. Compare pre/post FIFO loss and
consumer lag counters; do not infer loss from ordinary full history replacement.
Check PI activation and height gates in status. For detailed simultaneous activity
and height in a follow-up capture use FLOW_ACTIVE_HEIGHT_DIAG; no gains or validity
thresholds should change between observations. Persistent internal gaps with zero
FIFO loss implicate publication timing/history validity, not mailbox overwrite.
A good coverage result still does not guarantee every other PI activation gate.

## Verification

Six new native tests cover intermediate sample preservation with a slower consumer,
exact interval integral independent of latest mailbox gyro, repeated ring wrap,
endpoint cutoff, overflow and recovery, invalid publication markers, timestamp
reversal, micros wrap, producer validity, unchanged 10 ms / 5 ms limits and a loss
boundary with queued future records. Existing DIRECT, estimator, PI, storage and
all other native regression groups remain passing. The initial targeted failures
were test intervals shorter than the outer FLOW timing gate; fixtures were corrected
to test the intended window limits without changing production gates.

| Check | Final result |
| --- | --- |
| Full native suite | 443/443 PASS, 15 groups |
| FLOW velocity group | 84/84 PASS, including six new tests |
| ESP32-S3 release build | SUCCESS |
| Static RAM | 258808 / 327680 bytes (+704) |
| Flash | 1125933 / 6553600 bytes (+788) |
| Actual Cli::execute frame | 928 / 1536 bytes |
| SerialManager::update frame | 1520 bytes |
| FlowHold::update frame | 2640 bytes |
| MotionEstimator::consumeGyro frame | 48 bytes |
| SensorManager::publishMotionImu frame | 160 bytes |
| git diff --check | PASS |
| Upload / settings save / motors | None |

Size deltas use the preceding active-height build. Function frames are not total
nested stack usage. Static linker segment limits are more restrictive than the
headline total-RAM figure; redundant telemetry counters were removed to fit.
Hardware scheduling overhead and race stress on physical cores remain unmeasured.

Commands executed:

```text
pio test -c test/all_native.ini -e native
pio run -e esp32s3
python tools/check_cli_stack.py --objdump <Xtensa objdump> --elf .pio/build/esp32s3/firmware.elf
git diff --check
```

Logs: `.pio/flow-gyro-queue-tests.log`, `.pio/flow-gyro-queue-build.log`.
Implementation: new `Control/FlowGyroQueue.h`, Model-owned queue, producer wiring
in SensorManager, serial consumer wiring and MotionEstimator ingestion, appended
window loss reason and existing coverage diagnostics extension. Tests are in
`test/test_flow_velocity/gyro_queue_tests.h`. Existing unrelated changes were
preserved. No settings/schema change or validity-threshold relaxation was made.
