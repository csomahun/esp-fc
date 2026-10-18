# FLOW hover robustness - 2026-10-17

## Result

Option A: poll the configured FLOW UART on every SerialManager visit and retain
the existing 5000 us assembly limit. Ordinary USB/MSP/telemetry ports keep one
round-robin slot per visit. FLOW remains exclusive to its configured port; that
port is skipped by the ordinary reader, so bytes are never parsed twice. The
parser still reads at most 64 available bytes per visit and retains all framing,
error, backlog and assembly checks. FLOW results are now included in the same
visit's controller mailbox publication.

The old five-port schedule could turn a healthy fragmented packet into a 6250 us
assembly. The native regression reproduces that exact failure and processes the
same fragmentation in 1250 us with priority polling. At the existing default
115200 baud, a 14-byte 8N1 packet takes about 1.22 ms on the wire; nominal 1.25 ms
visits fit inside 5 ms. No evidence requires 10 ms, so it was not selected. Actual
hardware revisit maxima still need validation; slow/blocked main-loop service is
not disguised by increasing a parser threshold.

## Old versus new timing behavior

Previously one unreliable decoded frame invalidated velocity and reset its
filters. The next frame lost its preceding boundary, the third re-primed the
filters, and only the fourth recovered. PI reset/deactivation followed the initial
failure even when its previous accepted velocity was still fresh.

In VELOCITY_PI, a timing rejection can now keep the existing accepted velocity
strictly while its original age is <120000 us. Timestamp, sequence, dt, rotational
compensation, filtered velocity, live PI integral and correction stay unchanged.
The rejected packet does not update filters, generate a rotation integral,
advance the accepted endpoint, or integrate PI. Separate observed/trustworthy
boundary bookkeeping discards the unreliable interval. The first subsequent
reliable frame establishes a boundary; only a later reliable frame supplies a
new interval. Preserved filters need no extra priming when recovery is timely.
DIRECT control math and its reset behavior are unchanged.

The controller also enforces the 120 ms upper bound on a cached mailbox snapshot,
even if the configurable general FLOW timeout is longer. DIRECT keeps its existing
timeout behavior. At exactly 120000 us the old velocity becomes unavailable and normal reset/reprime
applies. A perfect 40 ms stream with one rejected frame may need 120 ms to reach
its first trustworthy new interval; it cannot use the old velocity at that
boundary. The continuous-recovery test uses 35 ms frames (105 ms to recovery).
Retention is bounded tolerance, not a promise to conceal every rejection pattern.

While retaining, gyro coverage from the accepted endpoint to the current visit
is checked without calculating rotation angles. The same history algorithm,
10 ms internal-gap, 5 ms terminal-tail and 120 ms maximum-window limits apply.
Invalid markers, overflow, missing history, gaps and excessive tail still disable
hold. No gyro samples, FLOW samples or timestamps are synthesized. Raw parser
rejection counters and observed frame diagnostics remain visible. Accepted
velocity sequence (including mode-80 debug[7]) stays fixed during retention;
raw valid-frame counters can continue advancing.

## Exact attitude/yaw audit

The existing combined estimator gate has three finite motion predicates:

| Cause | Existing limit / response |
| --- | --- |
| Roll magnitude | >0.349066 rad (about 20 degrees): immediate eligibility loss |
| Pitch magnitude | >0.349066 rad: immediate eligibility loss |
| Yaw gyro rate magnitude | >0.5 rad/s: immediate eligibility loss |

Its other input was imuValid=false. That is now classified as unavailable/stale,
nonfinite roll/pitch, nonfinite yaw or yaw rate, nonfinite roll/pitch gyro,
nonfinite accel, nonfinite/invalid quaternion, future timestamp, timestamp
regression, explicit reset, missing prior snapshot, or nonfinite derived inertial
state. FlowVelocitySample.attitudeReason records the exact reason while the legacy
aggregate reason strings remain compatible. Hard causes remain identifiable even
after their cached snapshot is disqualified. The controller's separate live-Euler
finiteness gate is unchanged and has its own counter.

Only a finite, timestamp-consistent publication marked temporarily unavailable
uses the existing accepted IMU retention, strictly inside its original 50000 us
age. There is no second attitude cache or yaw-specific invented availability bit.
Attitude/yaw grace counters mirror reuse of that whole accepted IMU snapshot.
A known finite excessive roll/pitch/yaw rate is not treated as an availability
failure, even when accompanied by valid=false. It invalidates immediately.
Those genuine motion limits were not relaxed to eliminate the remaining events.

NaN/Inf, invalid quaternion, timestamp corruption, nonfinite inertial state,
explicit reset and absence of an accepted snapshot cannot enter grace. Ordering
is checked against the last accepted timestamp even after a hard rejection.
Explicit reset cannot re-accept the same cached accel sequence. A newly accepted
snapshot is required for recovery. Grace never refreshes the cached timestamp;
at exactly 50 ms normal invalidation applies.

## PI reset review

| Path | Behavior |
| --- | --- |
| Disabled, disarmed, leaving ANGLE, aggregate receiver/failsafe loss, low throttle | Hard PI denial/reset |
| Pilot override | Hard reset for the affected axis; other axis remains independently eligible |
| Revision change | Existing live and bench PI configuration reset |
| Stale source/IMU/velocity/height; gyro/rotation failure; invalid data/configuration | Hard eligibility loss/reset |
| First activation after denial | Existing zero-correction activation frame; waits for a new accepted velocity |
| Retained timing/ToF/finite unavailable IMU | Soft hold; original accepted sequence suppresses repeated PI integration |
| DIRECT branch | Existing live PI reset on each visit; DIRECT axis/preview behavior preserved |
| Disarmed bench PI / proportional preview | Remain isolated from live PI; their resets do not clear live PI |

Velocity-filter resets still apply to actual calibration, revision, stale,
nonfinite, source and safety failures. Timing retention skips that destructive
path. Airborne height/dwell state continues to use existing fresh selected height
and armed state; a retained glitch does not make height unavailable. Receiver's
aggregate gate remains authoritative; its existing diagnostic split bits were
not repurposed as new control gates. PI additionally rejects nonfinite parameters
and integral/output state, including on duplicate sequences.

Malformed framing/raw-invalid FLOW still follows the existing immediate
flow_invalid gate; it is not accepted to keep hold active. All independent gates
remain active during a timing hold, including IMU 50 ms, ToF 150 ms, accepted
velocity 120 ms, height/source changes, gyro coverage, rotation configuration,
receiver, throttle, pilot input, revisions and nonfinite state. FLOW scale, K,
bias, Kp/Ki, maximum correction angles, activation heights and yaw trim are unchanged.

## Existing status commands

No new Blackbox mode or settings block was added.

* flow_gyro_coverage_status: velocity_retained_timing_glitch,
  velocity_retention_expired, velocity_retained_timing, attitude_yaw_reason,
  attitude_grace_uses, yaw_grace_uses, attitude_yaw_grace_expirations; exact failure
  counters appear under imu_pipeline_attitude_*, yaw_*, quaternion_*, gyro_*,
  accel_* and inertial_state_nonfinite. The flow_poll stage gives count,
  maximum revisit interval and current age.
* flow_active_gate_status: timing_glitch_recovered_without_PI_reset counts a
  controller-observed timing hold that recovers with both axes active and neither
  PI reset. Controller live-attitude nonfinite observations are counted separately.
* Existing parser, raw ToF, IMU, accepted-velocity, gyro and gate diagnostics remain.

Timing-retained counts are rejected-frame uses, including a trustworthy recovery
anchor whose preceding boundary was unavailable. They are not elapsed duration.
Expiry counts once per retained episode reaching 120 ms. Attitude counters count
rejected observations/gate evaluations, not disjoint physical sensor faults.
Whole-IMU grace reuse increments both attitude and yaw grace aliases; neither
counter implies permission to retain a NaN or exceed a finite motion limit.

## Validation and memory

Native tests cover the actual shared serial scheduling helper with the real
parser: every-visit FLOW progress, ordinary round-robin progress, one parse per
packet, and old 6250 us versus new 1250 us fragmented assembly. The target build
compiles the SerialManager wiring; host tests do not execute physical UART timing.

Integration tests use the real direct gyro queue, estimator, ToF selector and
FlowHold with a nonzero activation dwell. They verify unchanged accepted age,
no rejected-interval rotation, unchanged PI I/correction on held data, recovery
without a reset, repeated rejection and exact 120 ms expiry, ToF and IMU glitches,
exact attitude failure causes, cached reset/replay protection, gyro gap/tail/loss,
all independent control gates and per-axis pilot override. Existing DIRECT,
calibration, storage, gyro and ToF suites remain included. Historical tests that
expected immediate isolated timing failure were updated to the authorized hold
behavior; genuine expiry and hard-failure assertions remain.

Commands: `pio test -c test/all_native.ini -e native`, `pio run -e esp32s3`.
Logs: `.pio/flow-robustness-native.log`, `.pio/flow-robustness-build.log`;
UART comparison: `.pio/flow-robustness-uart.log`.

| Resource | Prior publication-fix build | This pass | Change |
| --- | --- | --- | --- |
| Static RAM | 257112 bytes | 257304 bytes | +192 bytes |
| Flash | 1132825 bytes | 1136205 bytes | +3380 bytes |
| Fixed diagnostics heap block | 200 bytes | 284 bytes | +84 bytes |

Nominal total data increase is 276 bytes before allocator alignment. The existing
allocation is enlarged; there is no additional allocation in a sensor/controller
visit. Target compilation verifies the 284-byte diagnostics size. Existing gyro,
history and publication-buffer allocations are unchanged. Actual task high-water
and physical CPU overhead are not claimed from native testing.

## Exact hardware validation procedure (manual)

1. Separately install the reviewed build. Preserve all existing gains, scale, K,
   bias, height settings and yaw trim. Do not reset counters midway through a test.
2. With the aircraft disarmed, wait for calibration/startup settling. Collect:

   ```text
   build_info
   get debug_mode
   flow_gyro_coverage_status
   flow_active_gate_status
   tof_height_diag_status
   ```

3. Keep the same FLOW UART baud and existing Blackbox mode used for comparison.
   Record a stationary interval. Check growing FLOW poll and valid-frame counts,
   nominal polling near 1250 us, maximum polling comfortably below 5000 us, and
   no normal fragmented-packet delayed-assembly increments. Ordinary USB/MSP and
   receiver/telemetry operation must continue. A >5 ms main-loop stall is still
   reported rather than silently accepted.
4. Repeat the established short hover/maneuver flight and land/disarm. Immediately
   collect those three status commands again, without reboot. Compare deltas and
   powered-segment transitions, not unsynchronized lifetime maxima.
5. For a timing hold, require accepted sequence/age to stay original, PI reset and
   deactivation counters to stay unchanged, and the recovery-without-reset counter
   to increment if recovery occurs before 120 ms. If no timing rejections occur,
   zero retention uses is expected and does not disprove the native fallback tests.
6. Retained ToF/IMU glitches must not add height/IMU deactivations inside their
   existing bounds. Classify any attitude_or_yaw event using the exact counters:
   real roll/pitch/yaw excursions remain valid immediate-stop reasons. Do not
   deliberately inject flight faults merely to test grace.
7. Bench-check missing FLOW with a controlled UART source pause beyond 120 ms
   while gyro/IMU/height remain healthy: velocity must become unavailable. Resume
   only complete, trustworthy packets; normal reset/reprime must occur after
   expiry. Exact 119999/120000 us and 49999/50000 us boundaries are verified by
   native tests, since human CLI snapshots cannot resolve that deadline precisely.

No flash, settings save or motor action was performed by this task. Hardware
hover improvement and actual polling/CPU margins remain pending validation.

Final verification: 468/468 native tests passed in 15 groups; ESP32-S3 build
SUCCESS; CLI frame 912/1536 bytes; git diff --check PASS. The final full run also
includes the explicit old-versus-new UART assembly comparison and the cached
controller test with a 240 ms general FLOW timeout still expiring velocity at
120 ms. No hardware was flashed.
