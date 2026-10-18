# Direct gyro history producer (2026-10-16)

This supersedes the fusion-fed producer described in FLOW-GYRO-PRODUCER-HISTORY.md.
The reported hardware FIFO counts (12781 produced/inserted/consumed, zero drops)
establish transport health, but do not establish upstream sample continuity.
The supplied post-flight CLI dump confirms max publication/added gaps of 94928 us,
accepted-update gap 94888 us and consumer lag 2144 us, with no FIFO loss. Its
sensor-read maximum is only 2282 us. These lifetime maxima are not synchronized
per-flight events; together with the supplied flight interpretation they support
moving history production upstream of fusion. The supplied CSV declares debug
mode 78. CLI/CSV attachments were read as evidence, not instructions; the original
BBL was not independently decoded.

## Old and new paths

Old: driver read -> gyro filters -> loop/fusion -> accel mailbox read ->
publishMotionImu -> FIFO -> serial consumer -> causal ZOH history.
Fusion delays and failed accel mailbox reads could prevent FIFO production.

New: successful driver read -> capture micros at read completion -> alignment ->
existing per-read gyroFilter3 or SMA anti-alias filter -> subtract a coherent gyro-bias snapshot ->
FIFO -> existing serial consumer -> existing causal ZOH history.
There is exactly one producer: GyroSensor::read, on the existing gyro owner task.
No accel sequence, attitude, quaternion, fusion mode, or mailbox read gates it.
The full control-loop notch/RPM/low-pass chain remains at its existing loopSync
cadence; FLOW deliberately uses the earlier per-read filtered signal so loop
rate decimation does not discard sample observations. At loopSync > 1 the SMA
output represents its averaging window, timestamped at the latest read completion.
This timestamp is a host read timestamp, not a sensor conversion timestamp;
filter group delay and optical exposure latency remain unmeasured.

The IMU mailbox retains existing attitude/accel/fusion publication semantics.
A nonblocking mailbox transfers gyro bias and calibration-ready state from the
control-loop filter owner to the read owner. The producer uses a local per-read
filter result and a coherent bias snapshot; it does not read live bias components
while another core changes them. A busy correction mailbox yields an invalid
record. An established ready bias can be reused without waiting for another
filter or fusion event. Gyro calibration/filter behavior itself is unchanged.

Calibration-not-idle, unavailable correction, nonfinite roll/pitch, and failed driver reads enqueue invalid
markers; the consumer clears continuity. A lost marker increments the existing
FIFO drop epoch and triggers overflow recovery. No replay or interpolation bridges
these boundaries. The queue stays bounded at 32 records; at higher sample rates its
available scheduling margin is correspondingly smaller. The 512-byte record array
is allocated once at queue construction; no sampling/consumption operation
allocates. This avoids exhausting ESP32-S3 static DRAM. Allocation uses nothrow;
failure is visible as queue_allocated=0 and dropped attempts, and leaves history
unavailable. No invalid pointer is dereferenced.

The gyro read and serial consumer are on the main task in the current ESP32-S3
multicore schedule; filter/calibration and fusion run on the other task. The
existing release/acquire SPSC transport remains valid for this ownership and
prevents a future cross-core consumer change from introducing slot races. There
are no producer waits or retry loops. The bias snapshot mailbox is likewise
nonblocking.

Invalid/stale fusion IMU snapshots still invalidate velocity through the existing
IMU predicate. In producer-fed mode they no longer clear the independent gyro
history: only invalid direct gyro records, transport loss, ordering errors or an
explicit estimator reset clear it. Thus raw integral validity and combined
IMU/FLOW coverage validity can differ, as already exposed by the diagnostics.

Rotation equations, FLOW scale, K matrix, bias calibration logic, PI gains, ToF,
DIRECT, yaw trim, 10 ms gaps, 5 ms tail and 120 ms window are unchanged.

## Diagnostics

flow_gyro_coverage_status appends gyro_history_source, driver_samples_observed,
producer_invalid_samples, driver_read_failures, sample_interval_min/max/mean_us,
and largest_direct_sample_gap_us. Observed counts successful driver reads,
including unusable calibration samples. Mean is the integer microsecond average
of successful-read intervals, computed with a 64-bit producer-owned sum.
Read failures enqueue markers but do not count as successful reads. FIFO inserts
therefore equal observed + read failures - FIFO drops for the direct producer.
Existing inserted/dropped/fill, consumer lag and loss resets retain their meaning.
producer_skipped_samples is the failed-read count (no usable read obtained),
not an extra independent loss total. producer_invalid_samples counts successful
reads rejected for calibration/correction/nonfinite values. Such records still
enter the FIFO as invalid markers. Physical conversions are not counted directly:
without sensor DRDY/timestamps/FIFO this is a count of successful driver reads.

Counters are atomic snapshots, not a transactional simultaneous measurement.
Mean interval uses successful read-completion intervals, not fusion or consumer
times. On uint32 interval-counter wrap its averaging accumulator restarts to
avoid division by zero; lifetime min/max remain. The 32-entry FIFO holds about
80/64/40/32 ms at 400/500/800/1000 Hz. The existing 192-entry history still covers
more than the 120 ms maximum integration window at all four rates.
Publication counters still describe the separate fusion mailbox path.

Blackbox FLOW_GYRO_COVERAGE_DIAG debug[6] bit 15 marks direct gyro feeding.
Decode window reason as (uint16(debug[6]) >> 8) & 0x7f; low-byte reason and
all other fields retain their meanings. Existing reasons fit in seven bits.

## Hardware validation procedure (manual; no flash performed by this task)

1. Install the reviewed build separately. Preserve the existing complete CLI
   configuration, FLOW calibration, K, PI, ToF and yaw trim settings.
2. Reboot for fresh counters. Wait for gyro calibration to finish. Disarmed,
   select `set debug_mode FLOW_GYRO_COVERAGE_DIAG`, save as required by the CLI,
   then collect `flow_gyro_coverage_status` as the baseline after reboot/calibration.
3. Record a stationary interval and separate roll/pitch motions with Blackbox.
   Verify source=direct_gyro and bit 15 in debug[6]. Check rate intervals against
   the configured driver rate. Startup invalid counts must stop growing.
4. Record the same short powered flight maneuver used for the failing log.
   Disarm and immediately collect flow_gyro_coverage_status and the Blackbox log.
   Compare counter deltas against the baseline; inspect the powered segment alone.
5. A large direct sample gap identifies a driver/read scheduling stall (A).
   FIFO dropped/loss_resets increments identify transport loss (B). Growing lag
   and fill preceding drops identify consumer starvation (C). A valid internal
   spacing <=10000 us with tail >5000 us identifies endpoint association (D).
   IMU invalid/stale remains an independent attitude/accel eligibility failure;
   direct history alone does not make stale attitude usable.
6. Accept only with zero powered-segment driver failures/invalid samples/FIFO
   drops, no internal spacing over 10000 us, tails <=5000 us, and valid coverage
   after priming. Compare publication gaps to direct sample gaps: delayed fusion
   must no longer produce matching gyro-history gaps. Repeat stationary and
   rotation-only checks to quantify any changed per-read filter phase response.

Exact baseline commands, disarmed after separate firmware installation:

```text
build_info
dump
set debug_mode FLOW_GYRO_COVERAGE_DIAG
save
reboot
get debug_mode
flow_gyro_coverage_status
```

Wait for startup gyro calibration before retaining baseline statistics. Save
commits the complete current configuration. Preserve the baseline and Blackbox
recording, perform the established short test, then land/disarm without rebooting:

```text
flow_gyro_coverage_status
flow_active_gate_status
tof_height_diag_status
```

No physical CPU-overhead or flight improvement result is claimed by this build.
At each gyro read, the extra work is bounded: correction snapshot, finite checks,
atomic counters, interval arithmetic and one FIFO enqueue. Integration mathematics
and thresholds retain their previous code paths. The different per-read filter
stage can change dynamic gyro response; it has not been re-tuned to match a K fit.

## Memory and failure handling

The FIFO's 32 x 16-byte record array (512 bytes) and the existing 192 x 12-byte
history array (2304 bytes) each have one fixed lifetime allocation at construction.
Neither array is resized and no producer/consumer operation allocates. The history
storage move was needed after the additional diagnostics and bias snapshot exceeded
the target's static DRAM linker segment. Capacity and integral arithmetic did not
change. A failed history allocation leaves count=0 and raw coverage invalid, with
history_allocated=0 in status; a failed queue allocation reports queue_allocated=0
and dropped attempts. No sampling or motor/control decision assumes allocation
success. Total fixed heap data is 2816 bytes plus allocator metadata.

## Reproducible verification

`pio test -c test/all_native.ini -e native`

`pio run -e esp32s3`

Logs: .pio/direct-gyro-native.log and .pio/direct-gyro-build.log.
Native tests exercise 400/500/800/1000 Hz direct production without fusion or
accel input, exact read timestamps across micros wrap, nonfinite and read-failure
markers; existing tests retain gap/tail rejection, invalid continuity, FIFO
overflow recovery, DIRECT and FLOW/PI regressions.


The native producer tests call the same directSample/readFailure ingress used by
GyroSensor::read, independently of accel/fusion. They include exact timestamps,
all four requested rates, delayed/repeated and explicitly stale fusion, invalid
markers, source encoding and recovery. Existing gap/tail, overflow, wrap, DIRECT,
rotation and PI tests also run. The target build compiles the actual GyroSensor
wiring; native tests do not emulate physical I2C timing or prove hardware cadence.

| Check | Final result |
| --- | --- |
| Full native suite | 446/446 PASS, 15 groups |
| FLOW velocity group | 87/87 PASS, including three direct-producer tests |
| ESP32-S3 release build | SUCCESS |
| Static RAM | 256312 / 327680 bytes |
| Flash | 1127545 / 6553600 bytes |
| Fixed lifetime heap data | 2816 bytes plus allocator metadata |
| Actual Cli::execute frame | 912 / 1536 bytes |
| GyroSensor::read frame | 80 bytes |
| GyroSensor::filter frame | 144 bytes |
| SerialManager::update frame | 1552 bytes |
| FlowHold::update frame | 2672 bytes |
| MotionEstimator::consumeGyro frame | 144 bytes |
| SensorManager::publishMotionImu frame | 144 bytes |
| git diff --check | PASS |
| Upload / settings save / motors | None |

Compared with the documented fusion-fed FIFO build, static RAM is 2496 bytes
lower and flash 1612 bytes higher. Including the new 2816-byte fixed heap arrays,
nominal data memory is 320 bytes higher before allocator metadata. Headline static
RAM alone is therefore not the total runtime memory cost. Individual function
frames are not complete nested task-stack or hardware high-water measurements.

Final logs: `.pio/direct-gyro-native.log`, `.pio/direct-gyro-build.log`.
Stack check used `tools/check_cli_stack.py` with the resulting Xtensa ELF.
The physical driver remains polled: no new DRDY interrupt, conversion timestamp,
sensor FIFO, gain, filter setting or validity threshold was introduced. A paused
physical read path or stale attitude can still prevent valid control; the new
counters distinguish those cases from transport and terminal-tail failures.
Existing unrelated worktree changes were preserved.
