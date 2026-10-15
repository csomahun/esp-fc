# Historical notes, verbatim archive

These describe the historical revision, NOT the current firmware. Source commit: fe36de3d227246ff13bc77b07b37f2c020992ce8.


---

# Archived source: fe36de3:docs/ATTITUDE-TIMING-REVIEW.md

# Attitude tracking review: October 4 flight logs

Read-only investigation of 131749 CSV recordings. User confirms props-on flight.
The initial investigation was read-only. The user subsequently explicitly approved
the bounded timing fix below; it is now implemented. No tuning was changed.

## Early departure evidence

Base recording, seconds from first row:

| Time | Pitch requested dps | Pitch measured dps | P | I | D | Motors |
|---|---:|---:|---:|---:|---:|---|
| 2.60 | 1 | 11 | -8 | 26 | -1 | 1711 1704 1726 1703 |
| 2.80 | -4 | 68 | -60 | -53 | -3 | 1641 1810 1741 1771 |
| 2.90 | -7 | -21 | 12 | -104 | 1 | 1710 1851 1772 1785 |
| 3.00 | -2 | -97 | 79 | -30 | -2 | 1825 1844 1832 1732 |

Rate response reverses while requests are small. These onset samples are not
clipped at maximum. Integral can temporarily outweigh proportional correction
at reversal (2.90 s), but that alone does not prove integral gain is wrong.
Ground contact time and physical thrust are not recorded. Do not derive an
unvalidated PID tune from these samples.

## Source-confirmed remaining timing defect

Fusion::begin sets Mahony/Madgwick sample rate from accelTimer.rate (nominal
400 Hz). Their begin methods only set invSampleFreq; update uses that fixed
interval to integrate gyro and feedback. Fusion::update has freshness checks
but no measured-dt adjustment or duplicate accelerometer sequence gate.
Sensor event delivery may be delayed/coalesced. Therefore nominal AHRS time can
differ from elapsed time even after the PID/gyro filter timing fix. This is a
source defect, not proof that it solely caused the observed departures. Existing
CONTROL_TIMING records neither fusion intervals nor actual firmware attitude.
A numerically correct rate-PID response cannot prove attitude integration is correct.

## Implemented bounded fix

For MAHONY and MADGWICK only:
1. Record last accepted accelerometer sequence and acquisition timestamp.
2. Skip repeated sequence events; use unsigned elapsed sample time on new data.
3. Update AHRS timestep without resetting quaternion or integral history.
4. Explicitly handle first sample, clock wrap, zero time and stale-gap recovery.
5. Preserve gains, axis mapping, motor protocol, receiver, safety thresholds,
   FLOW configuration and other experimental fusion modes.

Validation: actual Fusion integration under alternating 3/7 ms samples should
integrate constant 1 rad/s gyro to approximately 1 rad over 1 second, rather than
0.5 rad using fixed 2.5 ms steps. Repeat calls for one sequence must not advance
attitude. Add nominal-rate, rollover and stale-recovery cases; test both AHRS
implementations. Run full native suite and ESP32-S3 build. No flashing.

The initial automatic approval rejection was resolved by the user's explicit
approval. Fusion.cpp/Fusion.h now apply the change. First samples, zero intervals
and gaps of 25 ms or more use the nominal accelTimer interval. A stale gyro or
accelerometer rejection unprimes the timing clock; the next new sample uses the
nominal interval, and subsequent samples resume measured timing. Duplicate
sequences remain rejected after a stale check. Unsigned subtraction handles
microsecond-clock rollover. AHRS begin changes only timestep, preserving history.

The tests in test_accel_lsm303dlhc exercise both real AHRS implementations with
uneven timing, nominal timing, rollover, duplicate calls, long gaps, stale gyro
recovery and zero elapsed time, plus existing stationary tilt convergence tests.
Logs: `.pio/attitude-timing-tests.log`, `.pio/attitude-timing-build.log`.

No firmware flashed. CONTROL_TIMING still measures controller/PID/output timing,
not fusion timing. This change does not establish that the hardware can hover;
it also does not recover unobserved angular motion during a sensor outage.

After installing the build, with props removed, run `build_info` and verify the
new build identity. Check that the configurator attitude follows slow roll/pitch
movements and returns to level. Send the build_info output and report any lag,
wrong direction or failure to return to level. Keep the current gains and motor
settings for this comparison. Flight validation remains a separate step.

Verification completed: 372/372 native tests passed. ESP32-S3 build SUCCESS; RAM 257224/327680 bytes, flash 1064069/6553600 bytes. Nothing flashed.


---

# Archived source: fe36de3:docs/CONTROL-TIMING-FIX.md

# Control timing fixes

These are authorized runtime fixes following CONTROL_TIMING measurements, not
just diagnostic changes. No gains, axis mapping, motor protocol, sensor register
configuration, FLOW logic, height estimator, or safety thresholds were retuned.
Nothing flashed. Hardware stability has not been established.

## Changes

- Initialize the ISR higher-priority-task-woken flag to pdFALSE.
- Only enqueue a gyro notification when the read produces a new sample and the
  configured loop divider is due. Timer synchronization still executes each tick.
- Drain at most 63 queued notifications, processing the current gyro state once
  and current accelerometer state once. Queue events contain no sample payload;
  replaying old notifications could not reconstruct old samples. Gyro processing
  retains priority. The existing empty-queue safety path remains in place.
- PID I uses elapsed time between accepted filtered gyro read timestamps; D/F
  use its reciprocal. First sample, recovery after a safety rejection, and zero
  or >=25 ms intervals use nominal dt. The normal stale-sensor safety remains
  unchanged. Duplicate samples still skip PID. Rate remains the configured rate
  for configuration purposes; dt is the actual interval used in arithmetic.
- Gyro prefilter uses successful-read intervals. Subsequent gyro and PID filters
  update coefficients using their respective elapsed intervals without resetting
  signal history. Configured frequencies, weights and notch Q remain stored.
  FO/biquad frequencies are limited to 45% of instantaneous sample rate during
  discretization. PT filters use their configured continuous-time cutoff.
  Median/FIR remain sample-count filters. Other sensor/fusion filters are untouched.
- Flash staging grows from 128 to 2048 bytes; ordinary writes require a full
  1024-byte batch instead of flushing a partial buffer every Blackbox iteration.
  Forced sector-boundary/close flushes retain partial bytes. The chunk loop no
  longer issues a zero-length write for exact multiples. Journal begin is deferred
  until data is written. This reduces write frequency; it does NOT make flash
  asynchronous or eliminate flash stalls. Unflushed tail can be lost on power loss.

## Limits and verification

This cannot force an 800 Hz physical delivery rate. Timer notifications can still
coalesce when the sensor task is late; the L3G4200D is polled without a FIFO.
Shared latest-state delivery does not recover overwritten samples. Follow-up
hardware measurements must establish the achieved cadence and remaining jitter.
Neither moving flash writes to another task nor batching alone proves real-time
behavior. A further logger redesign may be needed if measured pauses persist.

Repeat the props-removed CONTROL-TIMING.md procedure. Send build_info, two CLI
snapshots and CONTROL_TIMING BBL/CSV. Check pid_dt_source is
GYRO_SAMPLE_ELAPSED_NOMINAL_FIRST_OR_INVALID. Internal dt now follows sample
read timestamps, while pid_dt_us measures execution scheduling; they need not be
identical each cycle. Check no reused-sample PID executions, fewer rapid duplicate
calls, and improved logging-on cadence. Do not infer hover stability from tests.

Files: src/main.cpp; Espfc.cpp; SensorManager.cpp; Controller.h/.cpp;
Control/Pid.h/.cpp; Filter.h/.cpp; Sensor/GyroSensor.h/.cpp;
Utils/FilterHelper.h/.cpp; Cli.h; Blackbox/BlackboxFlashfs.cpp under
lib/Espfc/src; lib/betaflight/src/platform.h; test/test_flow_hold/test_flow_hold.cpp;
Target/Queue.h; test/test_control_timing/test_control_timing.cpp;
docs/CONTROL-TIMING.md and this document.

Logs: .pio/timing-fix-tests.log and .pio/timing-fix-build.log.


---

# Archived source: fe36de3:docs/CONTROL-TIMING.md

# Control timing diagnostics

Diagnostic-only CONTROL_TIMING = 73, appended after FLOW_ROLL = 72. Storage
schema stays 7. The original instrumentation was diagnostic-only. See CONTROL-TIMING-FIX.md for the subsequent authorized timing changes.
Counters start at boot; status is read-only and does not reset them.

`control_timing_status` reads a coherent nonblocking mailbox. A busy mailbox may
skip a publication; snapshot_age_us exposes old snapshots. All accumulators have
one writer, the control task (gyro filter, controller, motor apply).

Measurement points:
- loop_dt_us: entry-to-entry Controller::update, including duplicate-sample and
  safety exits. This is NOT the sensor/main task polling loop.
- fresh_gyro_dt_us: completion-to-completion of NEW filtered gyro publications.
  This is software arrival, not physical ADC sampling time. Samples overwritten
  before filtering are not counted as filtered samples.
- pid_dt_us: start-to-start of controller passes that reach the outer/inner PID
  path after the unchanged safety and duplicate checks. Not execution duration.
- motor_update_dt_us: completion-to-completion of motor driver apply calls,
  including unchanged/disarmed commands. NOT timer pulse repetition or motor RPM.

PID dt now follows elapsed filtered-sample read timestamps after the first pass.
The first/invalid interval uses the configured nominal interval. CLI reports the
internal dt from the last executed pass; execution interval and sample interval
are distinct measurements. See CONTROL-TIMING-FIX.md. No new gyro normally means PID is skipped, NOT run
with reused data. total_pid_updates_without_fresh_gyro measures that separately.
`gyro_reused_this_cycle` means no NEW filtered publication since previous
controller call, including before the first sample; it does not imply PID ran.

First events prime clocks, not zero-length intervals. Interval counts, 64-bit
sums/counters, min/max/average are since boot; unsigned timestamp subtraction
handles micros rollover provided event gaps are less than one full wrap (~71 min).
Latest dt is retained when an event does not happen. Inspect flags and event
counts rather than interpreting retained dt as a new event.

Blackbox fields, microseconds saturated to signed 32767:

| Field | Meaning |
|---|---|
| debug[0] | latest controller interval |
| debug[1] | latest fresh filtered gyro arrival interval |
| debug[2] | latest actual PID pass interval |
| debug[3] | latest software motor apply interval |
| debug[4] | flags below |
| debug[5] | current consecutive controller calls without fresh gyro |
| debug[6] | maximum consecutive controller calls without fresh gyro |
| debug[7] | total controller calls modulo 32768 |

Flags: bit0 fresh gyro this controller iteration, bit1 no fresh gyro, bit2 PID
executed, bits3/4/5/6 loop/gyro/PID/motor interval has at least one measurement.
Fields are read on the control task after mixer apply when it runs, sharing the
latest controller iteration. They are last-event intervals, not fabricated
simultaneous sensor arrivals. Blackbox downsampling can miss individual cycles;
CLI cumulative counters retain those events. No serial printing in flight loops.

## Props-removed collection

After installing the built firmware yourself, remove all props and keep FLOW
 disabled. Run:

```text
build_info
set debug_mode = CONTROL_TIMING
save
```

After reboot wait for startup calibration. Run `control_timing_status`, wait
10 seconds, run it again; send both complete outputs and build_info. CLI may
alter workload, so also collect a short Blackbox recording outside CLI: arm
with props removed, remain at low throttle for about 10 seconds, then disarm.
Do not use this step for a loaded motor test. Send original BBL and decoded CSV,
not only screenshots. Do not change PID gains, protocol or filters for this test.

## Electrical capture

Probe yellow relative to black at each controller. Record supply voltage,
probe attenuation, sample rate/timebase, channel identity and exact commanded
motor value. Use DC coupling. Capture voltage high/low, high pulse width,
rising-edge period, min/max and mean of widths/periods over many pulses,
missing/extra pulses, and edge ringing if visible. Repeat identical command
values on all four channels, stepping upward then downward through a modest
props-removed range, stopping for unexpected behavior. Use the existing motor
test interface to hold a command; an armed attitude controller will vary outputs
and cannot be treated as a fixed-command source. No high-speed test is needed.

Source expectation for current ONESHOT125 is command 1000 -> 125 us,
1500 -> 187.5 us, 2000 -> 250 us; these endpoints describe encoding, not a request
to run unloaded motors at maximum. Async 2000 Hz nominal period is 500 us.
Measure these; this does NOT prove proprietary controller compatibility.
A hardware timer can repeat unchanged pulses faster than PID changes commands.

For response delay, capture command transition and independent optical RPM
signal on a common timebase. Report delay to first RPM change and settling,
separately for increases/decreases. Command waveform alone cannot measure motor
response. Do not assume the unused blue LED wire is RPM telemetry.

The supplied OTHER-architecture screenshot reads 2.400 ms period, 41.6% duty,
2.79 V high: inferred high width about 0.9984 ms and frequency about 416.7 Hz.
That is not the current nominal 125-250 us encoding. It cannot establish what
these controllers require unless its provenance is tied to these controllers.

## Files

New Control/ControlTiming.h and test/test_control_timing/test_control_timing.cpp.
Hooks: Sensor/GyroSensor.cpp, Controller.cpp, Output/Mixer.cpp.
Runtime ownership/mailbox: Model.h. CLI: Cli.h. Blackbox: Blackbox/Blackbox.cpp,
ModelConfig.h and lib/betaflight/src/platform.h enum additions.
Actual-controller regression: test/test_flow_hold/test_flow_hold.cpp.
All paths above are under lib/Espfc/src unless otherwise stated.

Verification logs: .pio/control-timing-tests.log and .pio/control-timing-build.log.


---

# Archived source: fe36de3:docs/FLIGHT-141152-RATE-TRACE.md

# 141152 airborne rate-control trace

User confirms base recording was airborne at 5?6 seconds. Times below are
relative to the first exported row, nearest recorded sample to each time.
Source: BTFL_BLACKBOX_LOG_20261004_141152.BBL.csv. Debug mode 72; FLOW offset
zero; ANGLE active. PID terms are Blackbox units, not pulse widths or torque.

| Time s | Pitch request deg/s | Pitch measured deg/s | P | I | D | Sum P+I+D+F | Mean rear minus front motor command |
|---|---:|---:|---:|---:|---:|---:|---:|
| 5.20 | 0 | 39 | -33 | 23 | -8 | -18 | -16 |
| 5.30 | -8 | 86 | -78 | -70 | 2 | -146 | -126.5 |
| 5.40 | -9 | -44 | 29 | -88 | 0 | -59 | -51 |
| 5.50 | 0 | -111 | 92 | 17 | -2 | 107 | 92.5 |
| 5.60 | 5 | 56 | -43 | 72 | -6 | 23 | 20 |
| 5.70 | -12 | 241 | -210 | -126 | -14 | -350 | -298.5 |

Rear-minus-front = (M1+M3-M2-M4)/2 using confirmed physical motor mapping.
The motor differential follows the summed PID sign, including reversals where
stored integral outweighs proportional braking. Similar roll example at 5.70 s:
request +10, measured +56, P=-51, I=208, D=-20, F=0 => sum +137.
Left-minus-right motor mean = (M3+M4-M1-M2)/2 = +117.5.
No motor reaches 2000 in these selected 5.2?5.7 s rows. This does not prove
physical thrust headroom or exclude brief clipping between selected rows.

Source trace: Control/Pid.cpp error=setpoint-measurement; I integrates error;
D differentiates negative measurement. Output/Mixers.h QUADX uses roll
[-,-,+,+], pitch [+,-,+,-], yaw [-,+,+,-]. Output/Mixer.cpp applies common
collective shift and, when necessary, span scaling. Thus recorded motor
commands are consistent with the software mixer signs, not evidence of an
obvious command sign reversal. This does not measure thrust or ESC latency.

Finding: growing oscillatory rate response and significant integral carryover
at rate reversal, on both roll and pitch. Integral involvement is observed;
excessive I gain as the root cause is a hypothesis, not proven. Motor lag,
filter lag and actuator response can also produce this pattern. An instantaneous
PID output opposing P alone is not automatically a software bug.

Separate source concern: outputSaturated freezes the entire I update, including
unwinding. It could impair later saturation recovery, but does not explain the
selected onset rows without evidence of saturation. Do not bundle a speculative
anti-windup rewrite with tuning changes.

Plan: preserve FLOW off, idle 1130 and verified mapping. First evaluate the
rate-loop I accumulation/reset and saturation handling with regression tests
and logged replay. Replay can validate controller arithmetic, not predict flight
with a new tune because the aircraft response would change. Then choose one
bounded change (I tuning if no implementation defect is found), keeping motor
protocol, filters and outer angle gain fixed for comparison. Do not choose a
numerical tune or claim a hardware fix from these CSVs alone. Prefer a properly
secured test fixture to another uncontrolled free-flight trial. No firmware or
settings changed by this analysis.


---

# Archived source: fe36de3:docs/FLIGHT-205642-REVIEW.md

# 205642 mode and rate comparison

Read-only analysis of the seven `BTFL_BLACKBOX_LOG_20261004_205642.BBL*.csv`
exports from the user's Downloads directory. No firmware/settings changes.
The BBL binary was not independently decoded. All exports report debug_mode=72,
rollPID=35,70,12,12,1; pitchPID=26,50,12,12,1; yawPID=40,70,0,0,1;
levelPID=10,0,0. The old banner date does not identify the exact installed source.

Times below are seconds from each CSV's first numeric row, not synchronized video
times or established liftoff times. Ignore the initial nonfinite mode row.
Mode flags describe selection; FLOW_ROLL bit5 provides actual ANGLE status,
bit6 AIRMODE selection (not its throttle latch). Motor output is a command, not
measured thrust or RPM. Large end-of-record peaks may include impact/handling.

## Mode comparison

| Export | Rows / duration | Selected modes while armed |
|---|---|---|
| base | 6730 / 11.63 s | Several early changes; ANGLE + AIRMODE throughout 8–10 s |
| (1) | 3328 / 5.74 s | ANGLE; AIRMODE selected briefly near start, off during 3–5 s |
| (2) | 3416 / 6.04 s | AIRMODE only |
| (3) | 13293 / 22.96 s | Neither ANGLE nor AIRMODE |
| (4) | 2606 / 4.48 s | Neither |
| (5) | 3114 / 5.36 s | Neither initially, then AIRMODE only |
| (6) | 2368 / 4.18 s | Neither; substantial pilot rate requests later |

All finite failsafePhase values are 0 and rxSignalReceived values are 1 in these
exports. The earlier CLI receiver failsafe is not demonstrated in these records.
FLOW roll correction is exactly zero throughout (2)..(6). In (1), it is zero during
the main departure; nonzero correction occurs earlier. The base has active FLOW
roll correction during departure. FLOW_ROLL does not log the pitch correction;
do not reconstruct it from a missing field. With ANGLE absent, the source gates
both FLOW attitude injections off.

## First sustained rate-tracking departures

Heuristic: while armed and rcCommand[3]>1400, absolute gyro minus setpoint error
exceeds 40 deg/s continuously for at least 100 ms. This is a consistent comparison
criterion, not proof of first physical motion. A blank means this criterion was
not reached, not that the axis never moved.

| Export | Roll | Pitch | Yaw |
|---|---:|---:|---:|
| base | 9.499 | 9.212 | 10.304 |
| (1) | 3.486 | 3.333 | 3.865 |
| (2) | 3.501 | 3.342 | 3.789 |
| (3) | 21.502 | 3.137 | — |
| (4) | 2.602 | 2.523 | — |
| (5) | 3.492 | 3.398 | 3.801 |
| (6) | 2.535 | 2.672 | — |

Pitch meets this criterion first in six of seven recordings; (6) is roll first.
Thus a primary yaw-only or ANGLE-only explanation is not supported.

Examples from early oscillation, before relying on terminal peaks:

- AIRMODE-only (2), 3.342 s: requested pitch=0, measured=+43 deg/s,
  P=-36, I=-17, D=+1. Rear-pair mean minus front-pair mean command=-43.5.
  At 3.441 s, gyro=+79, P=-66, I=-99, D=+3; differential=-139.
  These commands oppose positive pitch under the audited QUADX convention.
  By 3.541 s gyro=-23, P=+19 but I=-146 and D=+7; differential remains -101.5.
  I-term outweighs the newly opposing P-term after rate reversal.
- Neither mode (3), 3.137 s: requested pitch=0, gyro=-55,
  P=+46, I=-87, D=+11; differential=-26.5. At 3.236 s gyro=-76,
  P=+63, I=+3, D=-5; differential=+54. At 3.336 s gyro=+93,
  P=-77, I=-19, D=-5; differential=-88. A real logged rate oscillation exists
  even in the user-described better mode, with zero rate request.
- ANGLE-only (1), 3.434 s: pitch request=-7, gyro=+80,
  P=-72, I=-83, D=0; differential=-132. FLOW roll correction=0.

Differential is `(M1+M3-M2-M4)/2`, in logged analog command units, not physical
microseconds of ONESHOT125 pulses. These signs show software correction requests,
not proof that motor thrust followed them.

## Interpretation and next scope

The user's impression of easier initial takeoff without ANGLE/AIRMODE is compatible
with these data, but those modes do not remove all oscillation. Trials differ in
throttle, pilot input and duration, so this is not a controlled mode-only A/B test.

ANGLE adds attitude-to-rate control. AIRMODE is not another leveling mode. In this
working tree, the special ordinary-QUADX collective/scaling branch runs regardless
of AIRMODE; its generic AIRMODE mixer branch is an `else if`. AIRMODE still affects
low-throttle I-term resetting (`Controller::resetIterm`). Its selected state is
not automatically its active throttle-latched state.

The common rate-control/motor-response loop remains the useful investigation
target. I-term dominance around reversal is observed, but does not by itself prove
a coding defect, justify disabling I, or identify physical actuator delay. Retain
the current motor order; no evidence here supports another remap. Rate mode does
not provide automatic leveling or horizontal position hold, so translation alone
there is not evidence of a mapping failure.

Before further flight/tuning, replace the previously reported melted/repaired
propeller if it is still installed and secure the movable battery/ESP assembly.
Then assess the common rate loop before tuning ANGLE or FLOW. No arbitrary gains
or additional control changes were applied from this comparison.


---

# Archived source: fe36de3:docs/FLIGHT-LOG-REVIEW-20261003.md

# October 3 flight-log review

## Scope and interpretation

Read all 87 supplied October 3 CSV files: 313,556 rows, 86 unique file contents.
`111730.BBL.csv` is byte-identical to `113633.BBL.csv`; these are not independent trials.
No firmware, tuning or source recordings changed. Only this report, the JSON
metrics and a host-side analysis script were added.

Firmware headers form two groups: 42 files say Oct 2 17:03:11; 45 say Oct 3
15:49:48. All use revision 0000000, so the banner alone cannot establish an exact
source revision or whether individual settings changed between runs. Debug modes
70/71 demonstrate that timing/authority instrumentation exists in the newer logs.

Mode counts: I2C_HEALTH69=32, FLOW_PITCH63=18, HEIGHT_ESTIMATOR68=2,
FLOW_TIMING70=7, PITCH_AUTHORITY71=28. Custom mappings were checked against source;
early FLOW correction magnitudes may use older scaling, so cross-build numeric
gain comparisons are not made. Low validity bits have the documented meaning.

Metrics use any motor >1100 as a motor-activity proxy, NOT proof of flight or
arming. This includes ground spool-up and potentially post-impact activity.
Percentages are recorded-row occupancy, not independent sensor-frame probabilities.
ANGLE flags are logged AUX selections, not proof all internal safety gates passed.
Initial NaN mode fields are excluded rather than invented. Derived CSV heading
is not used as the firmware attitude; dedicated debug attitude is used instead.
Ground truth position, free-flight/held/props-off labels and impact times are absent.

## 1. ANGLE is absent in several non-hovering records

`Blackbox::updateMode` logs mode selections: ARM bit0, ANGLE bit1, AIRMODE bit20.
1048577 therefore means ARM+AIRMODE without ANGLE; 1048579 includes ANGLE.

Examples with ANGLE absent throughout known-mode motor-active rows:

- `185920.BBL (1).csv`: FLOW pitch active 0%, correction0, despite valid height
  throughout and valid velocity during much of the recording.
- `204329.BBL.csv` and `204329.BBL (1).csv`: velocity, rotation and height valid
  throughout motor-active rows; correction0 and ANGLE selection absent.
- `164056.BBL (10)/(11)/(12).csv`, `182758.BBL (2).csv` also lack ANGLE.

In `160201.BBL (3).csv`, ANGLE is absent about76% of known-mode motor-active
rows; control allowed is about24%, despite reason0 in the timing debug field.
This is strong evidence of mode gating, not a failed optical sensor in that run.

`Controller.cpp::updateOuterLoop` uses attitude feedback only in ANGLE; otherwise
sticks command angular rate. Centered sticks in rate mode do not command level
attitude. `FlowHold.h` explicitly blocks hold with `not_angle`.
AIRMODE does not replace ANGLE and does not enable self-leveling.
Desired-angle diagnostics can be retained/stale in rate mode, so their difference
from measured pitch must not be treated as an active attitude-tracking error there.

## 2. All recordings have a weak configured level response

Every header reports `levelPID=5,0,0`. This is separate from rate pitch26/50/12
and FLOW velocity gains. Blackbox copies the configured level gains directly.
`Control/Pid.h` defines LEVEL_PTERM_SCALE=.1; `Model.h` multiplies levelP by it.
Thus the nominal ANGLE law for this configuration is:

    desired pitch rate [deg/s] = 0.5 * (desired pitch - measured pitch) [deg]

This is before filtering, output limits or any runtime scaling. A10deg error
requests only5deg/s. Under an ideal rate-tracking approximation the outer-loop
time constant is roughly2s, not a prediction of actual vehicle recovery.
The repository fresh-config levelP45 would give4.5/s, nine times this gain;
that fact is not a recommendation to jump immediately to45 on this aircraft.

Recorded example: `160201.BBL (7).csv`, 6.601s from first row:

| Quantity | Value |
|---|---:|
| Desired pitch | -1.10deg |
| Measured pitch | +14.13deg |
| Requested pitch rate | -8deg/s |
| Measured pitch rate | +78deg/s |
| Requested/applied mixer pitch | -0.063 / -0.063 |
| Motors M1/M2/M3/M4 | 1847 / 2000 / 1936 / 1893 |
| Measured yaw rate | +20deg/s |

The approximately15.2deg error produces the expected rounded -8deg/s request.
There is already serious pitch departure here while instantaneous yaw is BELOW
the28.65deg/s FLOW guard. This rules out the yaw cutoff as a universal initiating
explanation. The rate controller is also failing to achieve the requested negative
rate at this instant; weak outer gain alone is not a complete proven crash cause.

## 3. Timing has improved in the newer records

Six of seven FLOW_TIMING files have zero recorded dt mismatch in motor-active rows.
In `160201.BBL (2).csv`, consecutive-sequence final snapshots show166 ACCEPTED and
one FILTER_PRIMING, over observed frame durations28.24..55.61ms. This is consistent
with the timestamp-window fix accommodating real jitter.

Across these seven logs, explicit reason codes observed are0 ACCEPTED,
15 ATTITUDE_OR_YAW,17 FILTER_PRIMING and, in `(5)`,4 FLOW_DT_OUT_OF_RANGE.
No explicit GYRO_TIMING_INVALID or GYRO_INTERVAL_MISMATCH codes appear in these
motor-active portions. `(5)` contains a saturated negative mismatch field, which
cannot be interpreted as an exact -32768us measurement.

Important diagnostic limitation found in source: `MotionEstimator::tick` can set
`controlVelocity.valid=false` for current attitude/yaw/IMU conditions without
updating its numeric rejection enum. Therefore reason0 alone does not establish
current validity; inspect validity/control flags too. Per-sequence summaries use
the last recorded row, and do not establish a perfect native sensor acceptance rate.

## 4. Yaw cutoff contributes, but is not the whole problem

The existing code rejects new FLOW velocity at |yaw rate|>.5rad/s (28.65deg/s), or
|roll|/|pitch|>20deg. Its optical rotation model compensates roll/pitch, not yaw.
Raising the yaw cutoff does not prove that rotating-image FLOW is valid translation.

`210919.BBL.csv` shows last valid incoming velocity around7.495s and last active
pitch correction around7.575s. Around7.6..7.8s the requested yaw rate is about1deg/s
but measured yaw averages48deg/s; by7.8..8.0s it averages65deg/s. Height and rotation
configuration/timing flags remain valid. This strongly matches the yaw guard;
that file lacks an explicit rejection enum to isolate it beyond doubt.
Reason15 in the newer timing files confirms attitude/yaw rejection occurs elsewhere,
but combines both conditions and cannot itself distinguish them.

The unrequested yaw and the loss of FLOW assistance are separate problems.
Existing logs do not identify whether yaw originates in thrust imbalance,
dynamic control response, contact, motor/prop trouble, or another cause.

## 5. QUADX desaturation is usually preserving requested pitch

Across the28 authority logs, requested and applied pitch debug values match in
about99.75% of motor-active rows at logged precision. Some files contain genuine
span scaling near large departures. This is evidence about commanded differential,
not proof of thrust or torque. Motor driver rounding/transport and stopped motors
must still be distinguished from pre-output mixer diagnostics.

`182758.BBL (1).csv`,1.799s:

- Desired pitch -0.20deg; measured +7.42deg.
- Desired pitch rate -4deg/s; measured +38deg/s.
- Requested/applied mixer pitch both -0.100.
- Motors1825,2000,1909,1908: mean front1954, mean rear1867, front advantage87 units.
- Yaw42deg/s.

The front pair is commanded harder and full requested pitch survives despite M2
reaching2000. The aircraft still moves away from the desired pitch at that moment.
Thus further mixer changes alone are not justified by this example. It also does
not prove a hardware fault: rate-controller dynamics and physical test conditions
remain alternative explanations.

## 6. Gyro/I2C shutdowns remain present in newer logs

Nine I2C_HEALTH files contain the gyro-fault flag somewhere in the full recording,
including two from the newer firmware group. Most motor-active samples look fresh
because the safety logic immediately stops motors at the stale threshold; examining
only powered samples would miss the fault.

| File | Fault time from first row | Gyro age | Motor outputs immediately after |
|---|---:|---:|---|
| `165946.BBL (1).csv` | 4.071473s | 25ms | 1000,1000,1000,1000 |
| `165946.BBL (3).csv` | 4.570923s | 26ms | 1000,1000,1000,1000 |

In `(1)`, preceding outputs are1891,2000,1958,1943 and failure count rises75->77.
In `(3)`, preceding failure count242 rises to243 at shutdown.
The safety behaves as designed. An airborne aircraft would fall after this shutdown;
the recordings cannot establish whether failure preceded contact in each trial.
Do not disable the stale-gyro safeguard. FLOW/ANGLE tuning cannot repair a bus fault.
The ultimate electrical/software/device cause still needs per-device transaction
metadata and physical investigation.

## 7. What changed, what remains uncertain, and next actions

Earlier FLOW_PITCH logs have substantial height/rotation invalidity. Example
`122718 (2)` has height valid throughout motor-active rows but rotation only42.7%
and velocity18.0%. Newer FLOW_PITCH logs show near100% rotation and height validity.
The signals support improvement, but modes, settings and physical trajectories
differ, so this is not a controlled before/after experiment. Historical failures
must not all be attributed to the current code.

Priority based on this broader evidence:

1. Confirm ANGLE selection and internal activation for intended hover operation.
   AIRMODE alone is insufficient. Query/inspect mode ranges; no invented AUX channel
   assignments are proposed.
2. Read back `pid_level_p/i/d` and level rate limit. Investigate why levelP is5;
   evaluate basic attitude tracking separately from FLOW tuning. No automatic retune.
3. Resolve recurring stale-gyro/I2C failures before another free-flight trial.
4. Split yaw versus tilt rejection and make a validated yaw threshold configurable;
   fix the tick-rejection diagnostic inconsistency too. These are proposed follow-up
   changes, not implemented in this analysis.
5. Validate FLOW estimates in controlled yaw motion before increasing the guard.
   Then tune FLOW only after the aircraft reliably tracks desired attitude.

Read-only CLI evidence to collect:

```text
build_info
get pid_level_
get flow_hold_
get flow_vel_
get flow_rot_
flow_hold_debug
flow_velocity_debug
flow_timing_status
i2c_health
```

No exact replacement PID gains are proven by these logs. Do not simultaneously
raise FLOW gains, angle limits and yaw threshold; that would obscure which change
helps and could admit false velocity. The files lack actual displacement/height
ground truth, so they cannot quantify hover position error or prove a20cm altitude.

`165946.BBL.csv` has nearly stationary gyro even during substantial commanded yaw
and changing motor outputs. It may be a props-off/restrained test; without the
operator's label it is not evidence of an airborne motor-response failure.
Post-impact extreme rates in other files similarly do not establish the initiating
fault. Operator confirmation of bench/held/free-flight recordings remains useful.

## Reproduction

```text
python tools/review_oct03_logs.py C:/Users/CSOMA-TLAPTOP/Downloads --output docs/flight-log-review-20261003.json
```

The JSON contains a per-file SHA256, firmware header, mode, sample counts,
mode-selection statistics and appropriate per-mode metrics. Source CSVs are read
unchanged. No firmware build/test/flash was necessary for this analysis-only task.


---

# Archived source: fe36de3:docs/FLOW-AIRMODE-ACTIVATION.md

# FLOW velocity-hold activation with AIRMODE

AIRMODE OFF retains the existing relative-height hysteresis and activation dwell. AIRMODE ON bypasses that gate and the FLOW low-throttle activation veto. It does not bypass arming, ANGLE selection, receiver/failsafe, calibration, sample/gyro freshness, timing, rotational-compensation validity when enabled, or usable scaling-height checks.

FLOW uses the AIRMODE AUX switch selection (`isSwitchActive(MODE_AIRMODE)`), not the mixer mode bit: the existing mixer bit is delayed until throttle exceeds 1400. The mixer latch and AIRMODE motor behavior are unchanged. Here `airmode_active` means the AIRMODE selection used by FLOW.

The velocity sample builder and its live validity check accept a positive finite camera height below `flow_min_height` only with AIRMODE selected. Existing height-source freshness and maximum-height checks remain. Thus relative height 0 m plus camera offset 0.05 m can provide scaling at takeoff. No scaling constants, height estimator equations or PI gains change.

The normal airborne gate continues updating independently for diagnostics and normal behavior on switching AIRMODE OFF. There is no airborne-height or dwell requirement in the AIRMODE activation decision. Existing new-sample/filter priming and configuration-change handling still apply; activation is permitted immediately, with outputs evaluated on accepted FLOW samples.

Legacy DIRECT mode, which has no airborne gate or metric-height scaling, retains its activation behavior. This change concerns the VELOCITY_PI airborne activation path.

`flow_hold_debug` and the existing FLOW HOLD stream now include:

- `airmode_active`: AIRMODE switch selected for FLOW.
- `normal_airborne_gate`: unmodified normal gate result.
- `airborne_gate_bypassed`: AIRMODE bypass selected for VELOCITY_PI.
- `flow_activation_allowed`: shared activation checks passed; individual axes can still be inactive due to stick override, priming or zero gain.
- `camera_height_used`: physical height in the velocity sample, metres; inspect validity before interpreting an invalid sample.
- `flow_roll_active`, `flow_pitch_active`: actual per-axis controller activity.

Regression coverage includes OFF below/above threshold and dwell, ON at zero relative height, remaining active below threshold, both switch directions while armed, invalid/stale FLOW, nonpositive/nonfinite/invalid height, calibration/gyro/RX/disarmed rejection, and live 0.05 m camera-height scaling. An older height test's valid velocity fixture now supplies its configured 0.20 m camera height instead of leaving it zero.

Files changed: `Control/FlowHold.h`, `Controller.cpp`, `MotionEstimator.h`, `SerialManager.cpp`, `Cli.h` under `lib/Espfc/src`; `test/test_flow_velocity/test_flow_velocity.cpp`; `test/test_height_estimator/test_height_estimator.cpp`; this document. No configuration layout/default changes. No flashing.

Validation: `pio test -c test/all_native.ini -e native`: 346/346 passed across 15 suites. `pio run -e esp32s3`: passed; RAM 238,280 bytes (72.7%), flash 1,045,877 bytes (16.0%). Logs: `.pio/airmode-tests.log` and `.pio/airmode-build.log`.


---

# Archived source: fe36de3:docs/FLOW-GUARD-RECOVERY.md

# FLOW guard and recovery fixes

This change fixes confirmed software issues. It does not establish that this
aircraft can hover reliably; attitude tracking and physical thrust response still
require hardware validation. No tuning values were applied or firmware flashed.

## Changes

- One shared attitude/yaw check serves incoming FLOW frames and the continuous
  validity check. It also rejects nonfinite attitude/yaw values.
- New append-only rejection codes:18 YAW_RATE_EXCEEDED,19 TILT_EXCEEDED. Code15
  remains reserved for old ATTITUDE_OR_YAW logs. Existing codes are not renumbered.
- Continuous invalidation now updates the numeric reason, rather than leaving
  ACCEPTED in FLOW_TIMING while the velocity-valid bit becomes false.
- Transient yaw/tilt rejection retains velocity-filter priming: the next complete
  good FLOW interval can be accepted immediately. It does not resurrect invalid
  measurements. Existing accepted-velocity cache timeout remains unchanged.
  Hard height/IMU/nonfinite faults still reset the filter.
- `flow_vel_yaw_max_dps` controls both checks, in degrees/second. Default28.64789
  is the previous0.5rad/s limit. Valid range1..360, finite only; zero does not
  disable the guard. No higher flight limit is selected automatically.
- Schema7 appends one4-byte float to ModelConfig. Exact same-target schemas1..6
  retain their stored prefix; missing guard setting gets the original limit.
  Invalid values fall back to that limit. Existing settings are not retuned.

## Diagnostics

```text
flow_control_status
flow_timing_status
get flow_vel_yaw_max_dps
```

`flow_control_status` reports actual ANGLE activation, AIRMODE selection,
ANGLE_REQUIRED when necessary, pitch inactivity reason, configured levelP,
effective outer-loop Kp, and the nominal rate request for a10deg error.
This exposes the logged levelP5 -> gain0.5/s relationship without silently
changing an aircraft's saved attitude tuning or mode assignments.

`flow_timing_status` adds current rejection, live yaw rate, guard setting and
current attitude-guard reason. Last-rejected-frame data and per-frame counters
remain separate: continuous guard invalidation does not count another FLOW frame.

FLOW_TIMING debug mapping is unchanged; debug[4] now distinguishes18 yaw and19
tilt. Debug[3] remains gyro age, not yaw rate. Use standard gyroADC[2] for yaw rate.

The setting uses normal CLI and save semantics:

```text
set flow_vel_yaw_max_dps = 28.64789
save
```

This restores the original limit; it is not an instruction to raise it for flight.
The roll/pitch guard stays20deg. Rotation compensation still models roll/pitch,
not yaw. A larger guard permits operation in an unvalidated optical regime until
bench measurements establish otherwise.

## Verification after the user installs firmware

1. With props removed, inspect `build_info`, `flow_control_status` and saved guard.
2. Select ANGLE; verify ANGLE_OK. AIRMODE alone must show ANGLE_REQUIRED. No mode
   is silently enabled and no receiver channel assignments are changed.
3. Complete stationary zero/height calibration. Rotate about yaw and inspect
   FLOW_TIMING or `flow_timing_status`: excessive yaw reports18, excessive tilt19.
   Return to the valid region and confirm recovery on the next good FLOW interval.
4. Record controlled yaw rotation with `flow_rot_capture` and standard gyro logging
   before deciding whether raising the limit admits false translation.
5. Independently establish reliable ANGLE attitude tracking. Read `get pid_level_`;
   the previously logged levelP5 yields a slow nominal angle response. Do not
   assume changing FLOW gains repairs failure to track desired attitude.

No changes to I2C clock/safety, PID gains, motor mapping, mixer, FLOW scale/signs,
height estimator or AIRMODE mixer/activation semantics are included.
The user's existing expanded FLOW gain/angle limits and5deg defaults are retained.

## Files and tests

Runtime: Control/FlowVelocity.h, Control/FlowHold.h, MotionEstimator.h,
SerialManager.cpp, Cli.h. Persistence: ModelConfig.h, Model.h, Storage.h.
Tests: test_flow_velocity (frame/tick guard, next-good recovery, threshold bounds,
NaN, save/load and v6 migration), test_flow_hold and test_height_estimator (schema
assertions). The preview clamp test explicitly sets1deg instead of depending on
the old default. Existing cache, mode-gate and fault tests remain in the full suite.

Final logs: `.pio/flow-guard-final-tests.log`, `.pio/flow-guard-final-build.log`.


---

# Archived source: fe36de3:docs/FLOW-HEIGHT-FALLBACK.md

# FLOW velocity height fallback

`flow_height_fallback_m` defaults to **0.30 m**, with a finite allowed range **0.05–1.00 m**. It is saved by the normal `save` command. EEPROM v5 appends four bytes; exact v1–v4 layouts migrate without altering existing tuning, using 0.30 m for the new setting. Runtime last-valid history is not persisted.

FLOW's velocity-height selector uses this priority:

1. Positive explicit `flow_height_override_m`.
2. Current fresh, positive, finite estimator camera height within the existing maximum bound.
3. While armed in VELOCITY_PI: last usable estimator camera height, no older than 500 ms, floored to `flow_height_fallback_m`.
4. While armed in VELOCITY_PI: fixed `flow_height_fallback_m`.

The fallback floor never applies to a current usable estimator height or explicit override. With AIRMODE selected, current 0.08 m stays 0.08 m. Invalid estimator plus recent 0.05/0.18 m uses 0.30 m; recent 0.42 m stays 0.42 m; after 500 ms it becomes 0.30 m. Cache age uses the source timestamp, not repeated reads or fallback output. DISARM clears the previous-flight cache. Normal acquisition/filter priming still applies when there are not yet accepted FLOW samples.

Only the control-velocity height path receives fallback. The height observer and its validity are unchanged. Flow sample validity/freshness, calibration, timing, gyro/rotation checks, RX/failsafe, enable, disarm, output limits and axis override still apply. Existing FLOW height bounds also remain. AIRMODE activation behavior is unchanged: ON bypasses the airborne gate; OFF still requires the normal airborne gate, which can independently inhibit control when observer height is invalid.

Use `flow_velocity_debug` or `flow_velocity_status` for:

```text
estimator_height_valid
flow_height_valid
flow_height_source
flow_height_used_m
last_valid_height_m
last_valid_height_age_ms
flow_height_fallback_m
fallback_active
```

Sources: ESTIMATOR, OVERRIDE, LAST_VALID, LAST_VALID_FLOORED, FALLBACK, INVALID. A never-acquired last-valid age is UINT32_MAX. The legacy `height_source` output and `flow_height_debug` source also report fallback correctly. Per-axis activity remains in `flow_hold_debug`.

Example configuration (not applied by this change):

```text
set flow_height_fallback_m 0.30
save
```

The regression tests cover all requested source/floor examples, expiry, absent history, override priority, continuing velocity/PI under invalid height, stale FLOW rejection, disarm, range validation, storage round-trip and v4 migration. Source selection changes do not rescale gains, rotate axes or change the height estimator. No firmware is flashed.

Validation: **351/351 native tests passed** across 15 suites. **ESP32-S3 build passed**: RAM 242,544 bytes (74.0%), flash 1,048,137 bytes (16.0%). Logs: `.pio/fallback-tests.log`, `.pio/fallback-build.log`.

Changed production files: `MotionEstimator.h`, `Control/FlowVelocity.h`, `Control/FlowHold.h`, `SerialManager.cpp`, `Cli.h`, `Model.h`, `ModelConfig.h`, `Storage.h` under `lib/Espfc/src`. Tests updated in `test_flow_velocity`, `test_flow_hold` and `test_height_estimator`.


---

# Archived source: fe36de3:docs/FLOW-HEIGHT-SMOOTHING.md

# Separate FLOW height and continuous stationary damping

Implementation is complete; real 20->50->20 hardware replay is still pending.
No recording was found in the repository or available text attachments. Therefore
no real-capture peak, plateau, delay, return error, or accuracy claim is made.
The defaults below are provisional diagnostic starting points, not measured tuning.
Nothing has been flashed or applied to the aircraft.

## FLOW scaling path

```
raw fused relative height
 -> median of three samples
 -> PT1, alpha = dt / (tau + dt), tau default 0.4 s
 -> camera ground offset added ONCE
 -> existing FLOW height selection/scaling
```

The filter samples completed native barometer-driven observer updates (~30 Hz),
using actual elapsed time. It does not advance when read repeatedly by the
scheduler. The first valid value seeds all three median entries and the PT1;
reset/reacquisition/divergence recovery and source transitions reinitialize the
filter to avoid carrying invalid old state. Existing bounded sensor-timeout and
height validity checks still gate FLOW. Invalid/nonfinite raw height or filtered
output cannot become valid through smoothing. The existing explicit height
override remains unchanged.

The raw fused height and velocity remain in `HeightTelemetry.height/velocity`,
observer traces, debug and captures. The takeoff gate still uses the existing raw
relative-height estimate. Only automatic height for FLOW scaling uses the new
filtered value. Horizontal scales, rotational coefficients, velocity PI, motors,
mixer and PID are untouched. Existing EEPROM configuration is unchanged.

`height_capture` rows now additionally contain `flow_filtered_relative_m`.
`height_status` / `height_compare` show raw fused, median, filtered relative and
FLOW camera heights. `flow_height_debug` identifies the actual selected FLOW
value and documents the updated filtered-height-plus-offset equation.

## Stationary does not imply ground contact

There is no physical ground-contact sensor in this repository. `groundConfirmed`
is conservative reference-position evidence: established by successful ground
calibration under the existing startup-on-ground assumption. It is latched false
on observed motion/arming or when filtered barometer leaves the reference band
(`abs(height) > height activation threshold`, currently default 0.12 m). A quiet
elevated plateau or a return near zero does NOT set it true again. A new ground
calibration is required. Pressure noise can conservatively revoke this evidence.
Do not interpret it as an independent landing/contact detector.

While disarmed and stationary for the existing 500 ms dwell:

- Ground reference still confirmed: existing zero-velocity/barometer anchor.
- Ground reference NOT confirmed: no stationary height snap and no acceleration
  bias integration. With dt in seconds:

```
decay = exp(-dt / tau_v)              # default tau_v = 0.3 s
height += previous_velocity * tau_v * (1 - decay)
velocity = previous_velocity * decay
```

This integrates the decaying velocity continuously instead of dropping its
remaining displacement or retaining velocity forever. At barometer updates:

```
Kh = 1 - exp(-baro_dt / tau_position) # provisional tau_position = 2 s
height += Kh * (filtered_baro_height - height)
Kv = 0                              # no stationary baro kick into velocity
```

The existing stationary-velocity divergence test is restricted to confirmed
ground, so it cannot force a barometer snap during this intentional damping.
Other nonfinite/divergence safety limits and explicit invalid-state recovery
remain. Recovery and fallback initialization can still reset invalid state;
continuity here describes NORMAL valid stationary operation, not hiding faults.
The existing armed/nonstationary observer equations are unchanged.

A residual 0.4 m/s velocity can still contribute up to 0.12 m displacement at
0.3 s damping time. That is why real replay is necessary before calling these
constants satisfactory; smoothing alone cannot prove the requested accuracy.

## Runtime diagnostic controls

Use these standalone CLI commands, disarmed and outside a capture:

```
height_flow_filter_tau 0.4
height_stationary_damping_tau 0.3
height_stationary_position_tau 2
height_status
```

Units are seconds. FLOW and velocity tau ranges are 0.05..2; slow-position tau
range is 0.5..10. These NEW diagnostic settings are deliberately runtime-only,
reset at reboot, and not saved by `save`. Existing persisted FLOW HOLD parameters
are unaffected. Changing tau preserves the current state. Do not mistake these
commands for saved aircraft calibration.

## Before/after replay and metrics

`tools/height_replay.py` now outputs before-height/velocity, after raw fused height,
and after FLOW-filtered relative height. The host-only
`tools/replay/HeightEstimatorBeforeFlowSmoothing.h` preserves the previous
stationary-anchor/no-prediction policy for the comparison. It is not firmware.
Both receive identical raw sensor inputs and the same baseline/observer settings.
The after-only diagnostic tau can be varied, for example:

```
python tools/height_replay.py capture.csv --output replay.csv --set height_flow_filter_tau=0.4 --set height_stationary_damping_tau=0.3
```

The CSV sensor schema remains documented in HEIGHT-OBSERVER-FIX.md. A 10 Hz
height-only recording can show observed height performance, but cannot recreate
missing high-rate acceleration/attitude history for an exact observer replay.

`tools/height_step_compare.py` reads replay CSV and requires externally supplied
movement/plateau times (seconds in the recording timestamp domain):

```
python tools/height_step_compare.py replay.csv --rise-time 10 --fall-time 15 --start-window 8 9 --plateau-window 12 14 --return-window 18 20
```

Those times are EXAMPLES, not inferred hardware event times. For before raw,
after raw and after FLOW it reports peak, high plateau mean/error relative to
0.50 m, rise/fall delay to the first 0.35 m crossing, and returned mean minus
initial mean. Missing crossings are null; invalid/missing plateau data are
rejected. Delays cannot be honestly measured without actual motion timing.

Real capture result table (pending input):

| Metric | Before | After raw | After FLOW |
|---|---|---|---|
| Peak | Not available | Not available | Not available |
| High plateau mean (nominal 0.50 m) | Not available | Not available | Not available |
| Rise / fall delay | Not available | Not available | Not available |
| Return-to-start error | Not available | Not available | Not available |

The +/-0.05..0.10 m target, transient overshoot and acceptable latency remain
hardware-validation requirements, not claims justified by a synthetic step.

## Changed files and validation

Firmware: HeightEstimator.h, HeightSettings.h (runtime telemetry only),
HeightCapture.h and Cli.h. Tests: test_height_estimator.cpp. Host replay:
height_replay.cpp, replay/HeightEstimatorBeforeFlowSmoothing.h and
height_step_compare.py. Documentation: this file.

Tests cover exact PT1 coefficient and median behavior, preserving raw fused state,
single offset application, invalid-state gating, exponential velocity/displacement
updates, no elevated stationary snap, slow convergence and ground-evidence latch.
Synthetic replay and metric checks do not substitute for the missing recording.

Validation:

- Full suite: 320/320 passing across 14 suites.
- Final targeted height suite after validity/source guards: 38/38 passing.
- Deterministic 65-second replay self-test: pass.
- Step-metric synthetic checks and invalid-input rejection: pass.
- ESP32-S3 build: SUCCESS; static RAM 202656 bytes (61.8%), flash 1032273
  bytes (15.8%). Nothing flashed.
- Real 20->50->20 replay: BLOCKED by missing recording and movement timestamps.
  The requested error/overshoot/latency target is not yet validated.

## Real recording now available

The earlier missing-fixture limitation is superseded by [the real recorded-data analysis](HEIGHT-REAL-REPLAY.md). Native observer history is still absent from that old 10 Hz capture; the new native recorder addresses the next hardware run.


---

# Archived source: fe36de3:docs/FLOW-RELIABILITY-AUTHORITY.md

# FLOW reliability and QUADX authority pass

## Scope and result

Implemented and host-tested; hardware acceptance rate, actual thrust response,
and the electrical cause of the previous I2C failures remain unproven.
No firmware was flashed. Motor order/pins, FLOW orientation/scales/rotation
coefficients, attitude/rate PID gains, receiver mapping, height observer,
AIRMODE activation gates, IR logic and stale-sensor flight safety were not retuned.
The deliberate flight-behavior change is QUADX desaturation, including AIRMODE OFF.

| Area | Result |
|---|---|
| FLOW timing/rejection | Exact timestamp-window integration replaces processing-loop accumulation; synthetic jitter/recovery passes. Needs hardware confirmation. |
| Cached velocity continuity | Preserved through rejected frames until existing timeout; next complete good frame can recover without re-priming the velocity filter. |
| Valid-but-unusable height | Uses existing fallback selection; estimator validity and FLOW usability are separate. |
| Mixer saturation | QUADX common-mode shift preserves differential when feasible; uniform R/P/Y scaling when infeasible. |
| Pitch authority diagnostics | New Blackbox mode and full CLI snapshot. |
| I2C failure observability | Per-address transaction metadata plus per-sensor freshness/failure counters; safety unchanged. |
| Calibration diagnostics | GOOD/NOISY/INVALID, range/duration/counts; optional persistent spread rejection. |
| FLOW persistence | Flight settings use existing storage; v6 appends optional spread threshold. |

## 1. Timing root cause and implementation

The old motion IMU mailbox used accelerometer sample identity/timestamps while
carrying the latest gyro value. FLOW rotation accumulated between processing
calls and reset when a FLOW frame was processed. Comparing only total durations
could reject ordinary scheduling jitter or accept intervals with wrong endpoints.
An 800 Hz controller iteration is not a FLOW measurement interval.

`Sensor/GyroSensor.cpp` publishes the timestamp of the filtered gyro sample.
`SensorManager.cpp` queues each new filtered gyro sample exactly once.
`FlowGyroWindow.h` contains a fixed 128-entry SPSC queue and a separate 128-point
consumer history. `SerialManager.cpp` drains it before processing FLOW. A frame
can wait nonblockingly up to 10 ms for its ending gyro bracket; no extrapolation
is performed. Overflow drops new queue entries and increments a diagnostic count.
At 800 Hz, 128 points cover approximately 160 ms; substantially faster gyro
configurations or long scheduling stalls can exhaust this history and reject data.

`MotionEstimator::onFlow` establishes consecutive FLOW timestamps.
`updateControlVelocity` integrates filtered roll/pitch gyro over exactly
`previous FLOW timestamp -> current FLOW timestamp`, with linearly interpolated
boundary rates and trapezoidal integration. Invalid/nonfinite gyro endpoints,
missing coverage, or segments longer than 10 ms reject the interval.
These are host sensor-read/UART-receive timestamps, not hardware-synchronized
exposure timestamps: unknown camera transport latency still needs measurement.

Processing order remains bias subtraction, rotational counts subtraction, axis
mapping, scale/height/dt conversion, velocity filtering, controller cache/PI.
Scales remain rad/count and rotation coefficients remain signed counts/radian.
The existing calibration, FLOW freshness/dt, height, attitude/yaw, gyro validity,
rotation configuration, finite-result and maximum-speed checks remain enforced.
The first failing condition is reported; counters are per processed FLOW frame,
not per 800 Hz controller iteration or malformed UART byte.

Rejection enum, in numeric order:

```text
0 ACCEPTED                     1 FLOW_SAMPLE_INVALID
2 FLOW_SAMPLE_STALE            3 FLOW_DT_INVALID
4 FLOW_DT_OUT_OF_RANGE         5 GYRO_SAMPLE_STALE
6 GYRO_TIMING_INVALID          7 GYRO_INTERVAL_MISMATCH
8 ROTATION_COMP_UNCONFIGURED   9 ROTATION_COMP_INVALID
10 HEIGHT_INVALID             11 CALIBRATION_INVALID
12 NONFINITE_RESULT           13 VELOCITY_OUT_OF_RANGE
14 SCALE_UNCONFIGURED          15 ATTITUDE_OR_YAW
16 ROTATION_SPIKE              17 FILTER_PRIMING
```

`flow_timing_status` reports received/accepted/rejected totals, per-reason totals,
queue drops, and the last rejected frame's FLOW/gyro dt, signed duration mismatch,
FLOW timestamp, requested gyro-window endpoints, gyro age, FLOW age and reason.
The last rejection remains visible after recovery. A duration mismatch of zero
alone does not prove a valid interval; inspect the reason and validity flags.

## 2. Height fallback

`usableEstimatorHeight` requires estimator validity, finite height, freshness
under 250 ms, and the existing control scaling domain: AIRMODE uses at least
0.05 m; otherwise the configured `flow_min_height`; both use `flow_max_height`.
This does not add an airborne threshold/delay to AIRMODE.

Priority: valid override, current usable estimate, last usable estimate no older
than 500 ms (floored to fallback), fixed fallback. Automatic fallback is restricted
to armed VELOCITY_PI. An explicit disarmed preview evaluates that selection
without updating control/cache state. A current usable 0.08 m is not floored;
an estimator-valid 0.005 m is unusable and can select the 0.30 m fallback.
Override priority and existing override semantics remain unchanged.

`flow_velocity_debug` exposes estimator validity/usability, selected height/source,
last usable height/age, fallback value/active state and armed-preview selection.
Preview source IDs: 0 invalid, 1 override, 2 fused estimator, 3 barometer fallback,
4 last valid, 5 last valid floored, 6 fixed fallback.

## 3. Mixer audit and fix

Source path: rate PID output -> `Output/Mixer.cpp::updateMixer` stabilized R/P/Y
mix -> throttle limit -> desaturation -> other channel/throttle contributions ->
motor limit -> `writeOutput` stop/safety handling -> final normalized clamp ->
configured motor endpoint mapping -> output driver.

Unchanged QUADX coefficients, after the existing yawReverse selection:

```text
M1 right rear  = T - R + P - Y
M2 right front = T - R - P + Y
M3 left rear   = T + R + P + Y
M4 left front  = T + R - P - Y
```

Negative mixer P increases fronts and decreases rears, as verified physically.
Previously AIRMODE OFF clipped individual outputs. AIRMODE ON constrained
collective using half the correction span, assuming symmetric extrema; yaw can
make those extrema asymmetric. Motor limiting occurred afterward, losing more
differential at reduced limits. Overrange normalization also failed to center
asymmetric correction extrema.

New QUADX logic uses actual correction min/max and actual motor-limit upper bound.
If their span fits, clamp collective to `[lower-min, upper-max]`, the nearest
feasible collective. If it cannot fit, uniformly scale R/P/Y to the available
span first, then choose feasible collective. Pitch is preserved ahead of requested
collective where possible; pitch is NOT specially prioritized over roll or yaw.
All three share proportional reduction when full requested differential is
physically impossible. One saturated front motor causes a common shift across all
four, preserving every pairwise difference unless span scaling is necessary.
Other mixer types retain their previous algorithm. Final limiting, motor stop,
arming safety and the existing global PID saturation/integrator policy remain.

Examples below use 1000..2000 endpoints; actual idle/endpoints can differ:

| Requested case | Old | New |
|---|---|---|
| Rear1900/front2050, AIRMODE OFF | Rear1900/front2000 | Rear1850/front2000 |
| Same, AIRMODE ON | Rear1850/front2000 | Same |
| R=.2,P=-.15,Y=-.1,T=.95, OFF | 1850,1900,1950,2000 | 1650,1700,1750,2000 |
| Same, ON | 1700,1750,1800,2000 | 1650,1700,1750,2000 |
| R=.8,P=-.7,Y=-.4,T=.95, ON | 1133,1333,1400,2000 | 1000,1200,1267,2000 |
| Pure pitch case, motor limit80%, ON | All1800 | 1650,1800,1650,1800 |

Applied mixer pitch is `(M1-M2+M3-M4)/4` in normalized pre-PWM units.
It describes the desaturated mixer output, not measured torque or post-disarm
motor output. Always check standard motor/armed fields too. Digital motor commands
alone cannot prove motor RPM, thrust balance, center of gravity or prop condition.

## 4. Exact new Blackbox maps

Both modes append enum values; existing mode numbers are not renumbered. Fields
are signed int16 and saturate at their limits. Only one debug mode is recorded
at a time. Select by the exact names below.

| Index | `FLOW_TIMING` | `PITCH_AUTHORITY` |
|---|---|---|
| debug[0] | FLOW dt, 10 us units | Desired pitch, degrees x100 |
| debug[1] | Covered gyro dt, 10 us units | Measured pitch, degrees x100 |
| debug[2] | gyro dt minus FLOW dt, us | Desired pitch rate, deg/s |
| debug[3] | Gyro age at frame processing, ms | Measured gyro pitch rate, deg/s |
| debug[4] | Rejection enum above | Requested mixer pitch x1000 |
| debug[5] | Cached accepted velocity age, ms | Applied mixer pitch x1000 |
| debug[6] | Incoming velocity sequence, low15 bits | Collective shift x1000 |
| debug[7] | Validity bits below | Saturation bits below |

FLOW_TIMING bits: 0 FLOW timing valid; 1 gyro interval valid; 2 rotation valid;
3 incoming velocity valid; 4 cached velocity valid for control; 5 correction held
from last accepted sample. Frame diagnostics repeat between FLOW frames; use
sequence changes when counting frames rather than counting Blackbox rows.

PITCH_AUTHORITY bits: 0 requested output exceeded upper bound; 1 requested output
fell below lower bound; 2 R/P/Y span was scaled; 3 actual mixer AIRMODE active.
These saturation bits describe the request before desaturation, not residual
clipping. Desired-minus-measured fields provide angle/rate errors.

Standard Blackbox gyro, RC command, PID P/I/D/F and motor fields supplement the
eight debug fields. The mode supplies pitch attitude/setpoint explicitly. The
`pitch_authority` CLI snapshot additionally prints pilot pitch, FLOW offset,
angle/rate errors, PID terms/output, R/P/Y contributions, collective request/result,
shift/scale, bounds flags and all four motor outputs. The CLI snapshot is not a
replacement for synchronized in-flight Blackbox recording. Separate pilot and
FLOW contributions are not both dedicated fields in PITCH_AUTHORITY; the final
desired angle is recorded directly. Use FLOW_PITCH in a separate diagnostic run
when the individual FLOW contribution is the primary question.

## 5. I2C diagnosis and safety

`i2c_health` retains per-sensor sample freshness, failure totals/consecutive counts,
and recovery history. It now adds per-sensor last failure time, role-to-bus-address
mapping, and up to eight per-address transaction records: last success/failure,
total/consecutive failures, last error/register, read/write operation, failed read
stage, failed read duration and timeout count. Shared addresses represent one
device; sensor-role counters distinguish logical sampling failures.

Operation IDs: 1 read, 2 write. Read stages: 1 register-pointer transaction,
2 requestFrom, 3 byte drain. Write-stage/duration metadata are zero (not measured).
Errors: 0 none, 1 TX buffer, 2 address NACK, 3 data NACK, 4 bus busy,
5 clock timeout, 6 short read, 7 identity mismatch.

Register-pointer write/endTransmission failure prevents a subsequent read.
Short requestFrom/drain results do not copy partial values to sensor buffers.
Write failures propagate; null nonempty write buffers reject safely. A failed
sensor read does not advance its freshness timestamp. Existing EspWire timeout
details remain available through bus status.

The 25 ms stale-gyro disarm/latch remains. Recovery remains disarmed-only,
bounded to three attempts spaced at least one second apart, with the existing
healthy-sample budget reset and gyro identity verification. Recovery resets the
software bus and probes identity; it is not a complete sensor-register reload
after a sensor power brownout. Nothing in these tests proves EMI, power, wiring,
or a specific sensor defect. I2C_HEALTH Blackbox mapping is unchanged; CLI metadata
provides the additional per-device details.

## 6. Zero calibration and persistence

Existing 100-sample bias/stddev calculation, startup scheduling/retries and finite
guards remain. `flow_calibration_status` and new alias `flow_calibration_quality`
report accepted/rejected samples, bias/stddev, min/max per axis, duration, validity,
result and quality. Stationarity remains the user's startup/bench assumption.
GOOD means valid calibration and both population stddev <=100 raw counts;
NOISY means valid but above that diagnostic boundary; INVALID means no valid bias.
This assessment is not a physical velocity-accuracy claim.

`flow_zero_max_stddev` is optional spread rejection in raw counts: 0 disables
spread rejection (default); positive values reject if either stddev exceeds it.
NaN/Inf remains invalid. Invalid calibration still blocks FLOW control.

Persistent flight settings audited:

| Storage block | CLI parameters |
|---|---|
| FlowHoldSettings | flow_hold_enable; flow_hold_kp_x/y; flow_hold_deadband_x/y; flow_hold_lpf_hz_x/y (flow_hold_lpf_hz aliases X); flow_hold_max_roll_deg/max_pitch_deg; flow_hold_swap_xy; flow_hold_invert_x/y; flow_hold_stick_deadband; flow_hold_sample_timeout_ms |
| FlowVelocitySettings | flow_hold_control_mode; flow_scale_x/y; flow_rot_comp_enable; flow_rot_x_roll/x_pitch/y_roll/y_pitch; flow_vel_kp_x/y; flow_vel_ki_x/y; flow_vel_i_limit_x/y; flow_vel_max_roll_deg/max_pitch_deg; flow_vel_lpf_hz; flow_vel_max_mps; flow_height_override_m; flow_min_height; flow_max_height |
| HeightSettings | flow_hold_activate_height_m; flow_hold_deactivate_height_m; flow_hold_activate_delay_ms, and existing height_* configuration |
| Appended fields | flow_height_fallback_m; new flow_zero_max_stddev |

`Model::preSave` copies the runtime working configuration into ModelConfig; normal
ConfigStorage EEPROM serialization writes it; load validation and `postLoad`
restore it. v6 adds exactly one float (4 bytes) after the v5 layout. Exact same-target
v1-v5 prefix layouts migrate with missing fields defaulted; v5 gets threshold0.
Unknown version/size is rejected, invalid blocks use existing safe validation.
Old firmware is not guaranteed to read v6. Fresh FLOW enable remains0.

Runtime-only: bias/calibration state, caches, filter/PI state, capture buffers,
streams, counters; `flow_stream_hz` is diagnostic cadence.
`flow_vel_correction_gain` affects the separate diagnostic world-velocity fusion,
not the VELOCITY_PI control path, and remains runtime-only. Numeric tuning limits
are unchanged in this pass, including existing VELOCITY_PI correction limits;
their separate removal has not been assumed or silently implemented here.

## 7. Commands and build identity

Commands to inspect the firmware (not run against hardware in this task):

```text
build_info
flow_timing_status
flow_velocity_debug
pitch_authority
i2c_health
flow_calibration_quality
flow_calibration_status
get flow_
```

Choose one Blackbox run configuration:

```text
set debug_mode = FLOW_TIMING
save
```

For the authority run instead:

```text
set debug_mode = PITCH_AUTHORITY
save
```

Optional calibration threshold syntax (0 restores permissive default):

```text
set flow_zero_max_stddev = 0
save
```

After a user-selected configuration change, save/reboot/get the exact changed
parameter to verify restoration. No flight tuning values were applied here.

ESP32-S3 `build_identity.py` generates a header with git revision/dirty indication
and a source fingerprint including project source files and build configuration.
`build_info` reports that, compile date/time, schema6 and feature identifier.
The fingerprint is not a binary or toolchain hash. It includes untracked source;
the git dirty suffix itself tracks modifications to tracked files. The script
does not define legacy ESPFC_REVISION, which also changes development defaults.
The CLI banner/MSP identity format remains compatible.

## 8. Files and validation

This pass changed the following implementation paths (the repository also contains
earlier uncommitted work, which is not attributed to this pass):

- Timing: `lib/Espfc/src/FlowGyroWindow.h` (new), `MotionEstimator.h`,
  `SensorManager.h/.cpp`, `Sensor/GyroSensor.cpp`, `SerialManager.h/.cpp`,
  `Control/FlowVelocity.h`, `Model.h`, `SensorHealth.h`.
- Mixer: `lib/Espfc/src/Output/Mixer.cpp`, runtime diagnostics in `Model.h`.
- CLI/Blackbox: `lib/Espfc/src/Cli.h`, `Blackbox/Blackbox.cpp`,
  `ModelConfig.h`, `lib/betaflight/src/platform.h`.
- I2C: `lib/Espfc/src/Device/BusI2C.cpp`, `Device/I2cTransaction.h`, `SensorHealth.h`.
- Calibration/configuration: `MotionEstimator.h`, `Control/FlowHold.h`,
  `ModelConfig.h`, `Model.h`, `Storage.h`, `Cli.h`.
- Build identity: `build_identity.py` (new), `platformio.ini` ESP32-S3 script entry.
- Tests: `test/test_fc/test_fc.cpp`, `test/test_flow_velocity/test_flow_velocity.cpp`,
  `test/test_flow_hold/test_flow_hold.cpp`, `test/test_i2c_health/test_i2c_health.cpp`.
- Documentation: `docs/FLOW-RELIABILITY-AUTHORITY.md` and corrected calibration
  criteria in `docs/FLOW-STARTUP-CALIBRATION.md`.

Focused regression coverage includes 800 Hz gyro/controller processing with
35/40/47/37.5/41.25 ms FLOW intervals, analytic integration oracle, isolated and
consecutive bad intervals, next-good recovery, cache continuity/timeout, clock
rollover, queue overflow, unusable-height preview/fallback, calibration quality
and v5 migration. Mixer tests exercise actual mixing and final motor output for
upper/lower pitch saturation, reverse pitch, roll, roll+pitch, asymmetric R/P/Y,
overrange scaling and reduced motor limits, with AIRMODE on/off coverage and
requested/applied diagnostic assertions. I2C tests verify operation metadata and
existing failure/safety behavior. Existing persistence tests save/reload settings
and verify runtime bias resets.

Complete native suite: 362/362 passed (`.pio/reliability-tests.log`). Additional
final mixer diagnostic assertions: 30/30 passed (`.pio/reliability-mixer-tests.log`).
ESP32-S3 build: SUCCESS (`.pio/reliability-build.log`). Verified the generated
git identity and source fingerprint `a095e4abaa27531e` are present in firmware.bin.
The Arduino framework emits its existing uartSetPins return-without-value warning.

Remaining hardware work: measure new FLOW acceptance/rejection ratios and queue
drops; compare gyro/FLOW interval alignment during rotation; confirm saturation
shift versus physical response using PITCH_AUTHORITY plus motor/PID fields; read
I2C failure metadata after a fault. None of the host tests certifies hover stability
or identifies the electrical fault. Motor differential now survives software
desaturation when feasible, but adequate physical pitch torque remains unproven.


---

# Archived source: fe36de3:docs/FLOW-ROLL.md

# FLOW_ROLL diagnostic

Diagnostic-only debug mode **72**, appended after PITCH_AUTHORITY71. Existing modes,
FLOW_PITCH output, rejection enum and persistence schema7 are unchanged. No gain,
mapping, guard, estimator, I2C, mixer, receiver or mode behavior changes.

## Why this mode

FLOW_LATERAL already shows lateral velocity and correction but does not capture the
final desired roll at the injection point. FLOW_ROLL records that complete chain.
The supplied225019 logs use FLOW_PITCH63 and levelPID10,0,0. The base file selects
ANGLE throughout its armed portion; `(1)` mixes ANGLE and rate mode; `(2)` and `(3)`
do not select ANGLE and have no active FLOW pitch correction. In the base recording,
around9s from its first row, measured roll rate is-114deg/s versus requested+6deg/s.
That shows a roll tracking departure, not its cause: lateral velocity and applied
roll offset are absent from that mode. Physical drift direction/impact time cannot
be established from this observation alone.

## Exact fields

| Field | Value | Scaling |
|---|---|---|
| debug[0] | Cached lateral velocity eligible for VELOCITY_PI; zero when unavailable | m/s x1000 |
| debug[1] | Actual FLOW roll offset passed into the ANGLE target | degrees x1000 |
| debug[2] | Pilot/base desired roll captured before addition | degrees x100 |
| debug[3] | Final desired roll captured after addition | degrees x100 |
| debug[4] | Measured firmware roll attitude | degrees x100 |
| debug[5] | Current incoming velocity rejection enum | unchanged integer code |
| debug[6] | Cached accepted velocity age | ms, saturated32767 |
| debug[7] | Flags below | unsigned low byte in signed int16 |

All float conversions saturate safely to signed16-bit. Nonfinite float values use0,
as in existing diagnostics. Age defaults to UINT32_MAX with no cache, which logs as
32767. An expired cache can still show its age; bit3 determines current eligibility.
No units should be inferred from an invalid field without consulting the flags.

Flags:

| Bit | Meaning |
|---|---|
| 0 | flow_hold_enable |
| 1 | VELOCITY_PI selected |
| 2 | Current incoming velocity sample valid |
| 3 | Cache fresh and velocity eligible for control |
| 4 | Roll PI active, enabled and actually eligible in ANGLE |
| 5 | ANGLE actually active |
| 6 | AIRMODE selected |
| 7 | Active roll correction held from the cached accepted sample |

Bit2 is current-sample validity, not a one-loop arrival pulse. On transient yaw/tilt
rejection bit2 can clear while bit3/4/7 remain set until the existing cache timeout.
This is expected persistence, not acceptance of a rejected sample. Rejection18 is
YAW_RATE_EXCEEDED;19 is TILT_EXCEEDED. The mode reads the existing corrected enum
from the controller input telemetry, not a separately inferred reason.

In rate mode no ANGLE injection occurs: base/final/correction diagnostic angles
are0, bit5 clear. They do not represent an active zero-degree attitude command.
In DIRECT mode bit1/4 clear, but debug[1] still truthfully reports any actual DIRECT
FLOW offset added in ANGLE; it must not be mistaken for a velocity PI output.
Pilot override can clear bit4 even with an eligible velocity cache.

## Capture points and synchronization

`Controller::outerLoop` calls the unchanged `updateFlowHold`, then builds a local
FlowRollDiag. It captures `state.desiredAngle.x` before adding `flowOffset.roll`,
records that exact offset, and captures `state.desiredAngle.x` again after addition.
It does not reconstruct the base by subtraction or recompute a proportional term.
The same iteration supplies attitude, velocity/cache/guard telemetry and flags.
After the existing outer PID updates, it captures actual desired roll rate and
gyro roll rate, stores the controller-owned snapshot, and publishes it to a
dedicated mailbox. Blackbox uses that controller snapshot; CLI reads a coherent
mailbox copy rather than separately reading fields across tasks.

This snapshot does not mutate control state or advance filters/caches. Its timestamp
identifies the last completed outer-loop iteration; a stopped/skipped controller
does not manufacture a new observation. The diagnostic targets the multicopter
outerLoop path, not the separate gimbal/robot controller.

## Commands

Select on the user-installed firmware:

```text
set debug_mode = FLOW_ROLL
save
```

Read-only named snapshot:

```text
flow_roll_debug
```

It prints timestamp_us, lateral_velocity_mps, flow_roll_correction_deg,
base_desired_roll_deg, final_desired_roll_deg, measured_roll_deg,
desired_roll_rate_dps, gyro_roll_rate_dps, velocity_valid, cached_velocity_valid,
cached_velocity_age_ms, correction_active, correction_held, rejection_reason,
angle_active, airmode_selected, flow_hold_enable and control_mode.
Standard setpoint[0]/gyroADC[0] provide roll rates in Blackbox; no extra debug
fields are consumed. Use ANGLE for the intended hold test; AIRMODE alone remains
insufficient. No settings were applied to hardware during implementation.

Expected verified convention: rightward lateral velocity positive -> negative
roll correction. Read the actual base+correction and final angle to see whether
that command is applied, then compare actual attitude/rate. The log does not itself
prove physical translation or thrust.

## Files and verification

- New `lib/Espfc/src/Blackbox/FlowRollDiag.h`: snapshot and encoder.
- `lib/Espfc/src/Controller.cpp`: actual injection-point capture.
- `lib/Espfc/src/Model.h`: runtime snapshot and mailbox; no saved-layout changes.
- `lib/Espfc/src/ModelConfig.h`, `lib/betaflight/src/platform.h`: append enum72.
- `lib/Espfc/src/Blackbox/Blackbox.cpp`: output the snapshot in the new mode.
- `lib/Espfc/src/Cli.h`: mode choice, command and help.
- `test/test_flow_hold/test_flow_hold.cpp`: actual-controller injection/sign tests,
  nonzero pilot addition, enable/mode/ANGLE gates, cached hold/timeout, rejection
  propagation and recovery, mailbox consistency, safe conversion/nonmutation,
  enum stability. Existing velocity guard tests exercise actual yaw/tilt generation.
- This document.

Verification logs: `.pio/flow-roll-tests.log` and `.pio/flow-roll-build.log`.
Complete native suite:366/366 passed. ESP32-S3:SUCCESS; RAM254184/327680 bytes,
flash1060381/6553600 bytes. The three new test groups exercise the actual controller
and encoder; the complete suite includes unchanged yaw/tilt recovery regressions.
Nothing flashed. This change does not claim to fix rightward drift.


---

# Archived source: fe36de3:docs/FLOW-VELOCITY-PERSISTENCE.md

# FLOW velocity sample persistence

The PI already retained its output for an unchanged sequence. However, MotionEstimator publishes rejected frames with invalid velocity/timing flags, and FlowHold previously used those flags to reset PI immediately. Thus intermittent timing/rotation rejection could create correction pulses even though a recent accepted velocity remained usable. This is a confirmed code path; it does not establish why hardware rotation timing rejects so many frames.

FlowHold now owns a separate last-accepted velocity sample. Only a valid sample with matching configuration revision, usable height, finite velocities and valid required timing/rotation can update it. The original sample timestamp is retained. A bad frame cannot refresh the cache or compute a new PI update.

For armed control, the cache is usable through `flow_hold_sample_timeout_ms` inclusive (normally 120 ms). PI updates only on a new accepted sequence. Between samples, including rejected timing/rotation frames, the previous correction remains applied without repeated integral updates. After expiry the normal PI reset clears output. A new accepted sample resumes updates.

The hold does not bypass source/IMU freshness, raw FLOW validity/freshness, zero calibration, usable physical scaling height, receiver/failsafe, enable, arming, ANGLE, AIRMODE/airborne gates or axis stick override. Configuration changes invalidate the cache. DIRECT mode clears it. Disarmed preview continues to use the incoming frame rather than a held control measurement. Height fallback, estimator fusion, mapping/scales, gains/limits, mixer and I2C safety are unchanged.

`flow_velocity_debug` / `flow_velocity_status` retain the incoming frame diagnostics and additionally report:

- `new_velocity_sample_valid`: a newly observed sequence passed acceptance on this controller update;
- `cached_velocity_valid`: an accepted cache exists and is within the timeout;
- `cached_velocity_age_ms`: age of its original timestamp; UINT32_MAX if never acquired;
- `velocity_valid_for_control`: fresh cache plus common flight gates;
- `correction_held_from_last_valid_sample`: an axis is active without a new accepted frame on this update;
- `cached_velocity_lateral`, `cached_velocity_longitudinal`: held values in m/s.

Individual axes can still be inactive due to stick override, zero gain or priming even when common gates pass. Diagnostics describe the published controller snapshot, so the new-sample event may not be visible on a slow CLI poll.

## Blackbox mapping change

For **FLOW_PITCH and FLOW_LATERAL only**, debug[3] now reports the cached velocity while valid for control. Debug[0..2], [4..6] retain their previous meanings. Decode debug[7] as an unsigned 16-bit mask:

| Bits | Meaning |
|---|---|
| 0..7 | Existing incoming FLOW/calibration/velocity/rotation/height, axis-active, saturation and stick-override flags |
| 8 | New accepted velocity sample |
| 9 | Cached velocity fresh |
| 10 | Velocity valid for control |
| 11 | Correction held |
| 12..15 | Cached sample age in 10 ms units, saturated at 150 ms |

The former high-byte raw FLOW age encoding is replaced in these two modes. Other FLOW debug modes retain their existing encoding. Incoming velocity/rotation bits can be clear while cache/control/held bits and axis-active remain set: that now explicitly represents bounded retention after a rejected frame.

The regression runs 800 Hz control with 25 Hz FLOW, configured rotation compensation, +0.18 m/s longitudinal velocity, Kp=5 and a one-degree limit. It checks continuous -0.90-degree output, held output during bad rotation/timing frames, exact timeout expiry, recovery to -0.80 degrees at +0.16 m/s, and immediate RX gate shutdown. Blackbox cached velocity/output/flags are also asserted.

Changed files: `lib/Espfc/src/Control/FlowHold.h`, `lib/Espfc/src/Blackbox/FlowLog.h`, `lib/Espfc/src/Cli.h`, `test/test_flow_velocity/test_flow_velocity.cpp`, and this document. No EEPROM changes or firmware flashing.

Validation: **352/352 tests passed** across all 15 native suites; **ESP32-S3 build passed**. RAM 242,752 bytes (74.1%); flash 1,049,177 bytes (16.0%). Logs: `.pio/persistence-tests.log`, `.pio/persistence-build.log`. DIRECT mode retains its original exclusive timeout boundary; VELOCITY_PI uses the requested inclusive boundary. Existing configuration-change priming behavior is preserved.


---

# Archived source: fe36de3:docs/HEIGHT-GROUND-CALIBRATION.md

# Ground baseline acquisition: hardware-informed revision

This revision changes only ground acquisition, its diagnostic status, and tests.
The fixed observer prediction/correction equations, stationary anchoring, pressure
filters, divergence handling, motors/mixer, receiver, PID, FLOW calibration/signs,
and IR are unchanged. No settings or EEPROM layout changed. Nothing was flashed.

## Why the stationary hardware was rejected

The previous implementation required all of these:

- Raw pressure SD <=12 Pa and naive SD/sqrt(N) <=0.75 Pa.
- Four one-second block means with estimated standard error <=0.75 Pa.
- First/second two-second means differing by <=2 Pa.
- Every consecutive pair of one-second means differing by <=3 Pa.

Your stationary characterization measured one-second jumps up to 7.4 Pa and
two-second jumps up to 3.4415 Pa, while the two five-second means differed by only
0.19595 Pa. Its one-second mean SD was 2.6041 Pa. The short-window conditions were
therefore too restrictive for this hardware's stationary correlated noise.
`last_rejection=WINDOW_MEANS_DRIFTING` confirms that a completed attempt failed
at least one of those drift conditions. The rejected interval itself was not
included, so it is impossible to identify which particular condition triggered
that attempt from the subsequent 52-sample snapshot alone.

The 0.9615 Pa naive error in the current 52-sample snapshot made noise_ok false,
but the attempt was still collecting. It does not establish the noise error of
the previous completed attempt. A failed complete window was discarded, resetting
its timer; this explains seeing ~1.7 seconds after waiting over 10 seconds.

There was also a real incomplete-window calculation bug: missing block means
were zero and participated in variance and first/second-half subtraction. It
produced the ~28569 Pa error and ~-98968 Pa difference. These values fed
`window_drift_ok`, so that flag was wrong during collection. However, the separate
completeness/elapsed-time gate prevented an incomplete interval from being
accepted or rejected as WINDOW_MEANS_DRIFTING. Thus the bogus diagnostics were
not the cause of an early drift rejection. Complete windows still faced the
unrealistic limits above. Raw-noise calculations did not use the zero blocks.

## Exact algorithm

A fixed 256-entry ring holds compensated pressure and timestamps. It retains
12 complete half-second bins and the current partial bin: approximately 6 to
6.5 seconds at the measured 29.64 Hz rate. There is no dynamic allocation.

Every half-second boundary after the first four complete seconds, evaluate the
latest complete four-second interval. This advances by half a second; failed
candidates leave the ring intact. There is no half-second or one-second difference
acceptance threshold.

A qualifying interval requires:

1. Disarmed and valid stationary IMU throughout the usable interval. Existing
   criteria remain: gyro magnitude on each axis <0.15 rad/s, acceleration
   magnitude within 0.35 m/s^2 of gravity, and fresh valid IMU timing/attitude.
   An invalid IMU frame between pressure frames also breaks continuity.
2. At least 100 candidate pressure samples, four complete elapsed seconds, and
   at least eight usable samples in each of eight complete half-second bins.
   These half-second counts validate coverage, not mean stability.
3. Isolated outliers are identified relative to the candidate median using
   `abs(pressure - median) > max(15 Pa, 6 * 1.4826 * MAD)`.
   At most floor(N/20) samples (5%) may be excluded, and the remaining sample SD
   must be <=15 Pa. This allows a rare spike without accepting a broadly noisy
   distribution. The unmodified raw SD, MAD, inlier SD and exclusion count are
   all reported. `raw_noise_ok` denotes this gross-noise test, not an independent
   hard limit on raw SD including isolated spikes.
4. The two consecutive complete two-second means, excluding the isolated
   outliers, must differ by <=6 Pa in magnitude.

The final reference is the four-second candidate's 20%-trimmed pressure mean
(discard floor(N/5) samples from each sorted tail). Every rejected isolated point
lies in a trimmed tail when the 5% limit passes. The baseline is accepted on the
first qualifying boundary. In particular, it does not wait for the entire ring
to fill or for the 20-second timeout.

Why these thresholds: 15 Pa is about 2.1 times the measured 7.0792 Pa raw SD,
providing a gross-instability guard instead of imposing centimetre-level sample
precision. The 6 Pa two-second difference is about 1.74 times the measured
3.4415 Pa maximum, with headroom for stationary noise. The six-sigma MAD test and
5% cap reject rare isolated spikes without letting that mechanism remove large
fractions of a genuinely unstable signal. These are explicit initial hardware-
informed operating bounds, not a claim of a guaranteed altitude accuracy.

The naive standard error is informational only. `block_standard_error` uses only
complete usable non-overlapping two-second blocks in the retained interval, and
requires at least two blocks. `baseline_uncertainty_estimate` is half the absolute
difference between the candidate's two two-second means. Both are descriptive
statistics, not independence-based confidence intervals or additional gates.

Acceptance retains the existing observer transition: height = 0, velocity = 0,
acceleration integration/filter history reset. The baseline then freezes exactly
as before. Bias collection remains runtime-only; discarded attempts reset its
accumulator, and pressure-only candidate failures do not discard it. No observer
gains, physical units, correction equations or filter defaults were changed.

## Retry, continuity and counters

A pressure-noise/drift rejection retains the samples and advances the candidate
at the next complete half-second boundary. Short excursions therefore age out
without repeatedly resetting acquisition. A sustained monotonic drift remains
rejected even when raw SD itself is below the gross-noise limit.

An attempt lasts up to 20 seconds. Timeout starts a new attempt, preserves total
acquisition time and counters, and continues automatically. Motion, invalid IMU,
invalid pressure, a pressure gap >150 ms, or buffer overflow discard the unusable
interval earlier. A repeated motion/invalid indication with no samples left does
not repeatedly increment the discard counter. The next stationary interval must
still supply four complete seconds; data across motion/gaps are never combined.

- `calibration_total_elapsed_s`: time since this calibration started, including
  retries/waiting; freezes at acceptance.
- `calibration_attempt_elapsed_s`: time since the current attempt began.
- `calibration_attempt_count`: first attempt plus timeout/continuity restarts.
- `calibration_rejection_count`: failed complete candidates, discarded nonempty
  intervals, and timeout rejections. This is NOT attempt_count minus one.
- `reject_noise_count`, `reject_window_drift_count`, `reject_imu_motion_count`,
  `reject_insufficient_data_count`: categorized rejection events. IMU-invalid
  interruptions use the motion/IMU counter; invalid/gapped/overflow pressure,
  insufficient coverage and other interruptions use insufficient-data.
- `timeout_count`: explicit 20-second timeout events, also included in the
  applicable rejection category.

Explicit `height_calibrate_ground` / full ground reset starts a new diagnostic
session and clears these calibration-specific counters. Observer lifecycle
counters are unchanged.

## Status and unavailable values

`height_calibration_status` now reports the timers/counters above plus:

- `samples_in_current_window` and `candidate_interval_samples` (retained ring
  versus the actual four-second candidate).
- `complete_0.5s_windows`, `complete_1s_windows`, `complete_2s_windows`.
- Raw pressure mean/SD/MAD, inlier SD, isolated-outlier count, diagnostic naive
  error and complete-block error.
- Latest and preceding COMPLETE half/one-second means and differences.
- `first_complete_2s_mean`, `last_complete_2s_mean`,
  `two_second_mean_difference`, `baseline_uncertainty_estimate`.
- `imu_stationary`, `gyro_stationary`, `accel_stationary`, `enough_samples`,
  `raw_noise_ok`, `long_window_stability_ok`, `imu_stationary_ok`.
- Candidate baseline, current reason, last rejection reason, baseline validity.

Any unavailable statistic prints `N/A`. A first complete one-second window with
a partial second window cannot produce a numeric one-second difference or
complete-two-second error. Raw statistics before four seconds describe available
samples; thereafter they describe the candidate's four complete seconds.
Complete-window counts require time coverage AND usable sample counts. They do
not silently treat missing data as zero. Acquisition may show false readiness
flags while collecting; this is not a rejection until a completed candidate is
evaluated or a real interruption/timeout occurs.

## Tests and build

The deterministic hardware-shaped fixture has mean 98955 Pa, raw SD 7.3494 Pa,
MAD 3 Pa, maximum half-second difference 8 Pa, maximum one-second difference
7 Pa, and zero difference between the two five-second means. It is accepted at
4.0333 seconds. The test checks these statistics, rather than merely labeling a
quiet artificial sequence as realistic. This fixture models the supplied summary;
it is not a replay of raw hardware samples, which were not supplied.

New regressions cover incomplete-window N/A formatting and no false rejection,
sliding retention after excursions, monotonic drift of tens of Pa, the 20-second
retry and separate wall clock, gross noise, isolated spikes, missing-data timeout,
one rejection per motion interruption, between-pressure invalid IMU, timestamp
rollover, and exact zero observer initialization. The previous runaway/observer,
FLOW, PID/mixer/receiver, MSP, sensor and IR regressions remain in the full suite.

Validation completed:

- `pio test -c test/all_native.ini -e native`: 317/317 passing across all 14 suites.
- Height suite after the final C++11 compatibility adjustment: 35/35 passing.
- `python tools/height_replay.py --self-test`: passed; previous observer replay
  remains deterministic and bounded.
- `pio run -e esp32s3`: SUCCESS, 31.365 seconds, no warnings in the final log.
- RAM: 202144 / 327680 bytes (61.7%), +2720 bytes from the previous build.
- Flash: 1030797 / 6553600 bytes (15.7%), +3064 bytes from the previous build.
- No flash/upload command was run. Real-hardware verification remains pending.

Logs: `.pio/ground-sliding-all-tests.log`, `.pio/ground-sliding-tests.log`,
`.pio/ground-sliding-build.log`. The first embedded build exposed a C++11 aggregate
assignment incompatibility; assigning the two fields explicitly fixed it without
changing behavior. The final build and height tests passed afterward.

## Hardware verification (props removed, no automatic tuning)

Keep disarmed and stationary, with FLOW HOLD disabled for bench testing.

```
height_calibrate_ground
height_calibration_status
```

The second command can be used during collection. Before complete blocks exist,
expect N/A, not enormous pressure differences. At about 4 seconds, a qualifying
interval should accept. If a pressure excursion delays acceptance, repeated
status calls should show total/attempt time progressing and retained samples,
not a reset every four seconds. If it still rejects, save status including raw
and inlier SD, outlier count, both two-second means and rejection counters.

After baseline acceptance:

```
height_status
height_observer_capture 10
height_soak 60
height_counters
```

Wait for each capture dump to complete before the next command. Confirm near-zero
stationary height/velocity and zero observer math errors. The previous complete
props-off known-height/step retest guide remains in HEIGHT-OBSERVER-FIX.md.
No hardware success is claimed until this revised acquisition is measured on
this sensor. No firmware was flashed by this task.

## Files changed in this revision

- `lib/Espfc/src/HeightStatistics.h`: bounded sliding acquisition, robust statistics,
  complete-window validity, counters and status formatter.
- `lib/Espfc/src/HeightEstimator.h`: calibration-only reset/continuity integration;
  observer equations remain unchanged.
- `lib/Espfc/src/Cli.h`: new calibration status and acquisition acknowledgement.
- `test/test_height_estimator/test_height_estimator.cpp`: hardware-shaped and
  negative regressions; old low-drift test raised to tens-of-Pa drift to match
  the new documented 6 Pa acceptance boundary.
- `docs/HEIGHT-GROUND-CALIBRATION.md`, `docs/HEIGHT-OBSERVER-FIX.md`,
  `docs/HEIGHT-ESTIMATOR.md`: report and current acquisition documentation.


---

# Archived source: fe36de3:docs/HEIGHT-OBSERVER-FIX.md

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


---

# Archived source: fe36de3:docs/HEIGHT-REAL-REPLAY.md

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


---

# Archived source: fe36de3:docs/HEIGHT-STARTUP-GROUND.md

# Automatic startup ground calibration

No `height_calibrate_ground` command is needed for normal startup. The estimator already collected a baseline automatically when none existed; this change makes that lifecycle visible, explicitly discards unfinished acquisition on ARM, and adds conservative disarmed ground-reference drift tracking.

## Startup and quality checks

With the aircraft stationary and disarmed, the normal IMU/barometer scheduler feeds the same `GroundPressureWindow` used by manual calibration. There are no waits, delays, extra sensor reads or EEPROM writes.

- Valid, fresh IMU with a valid attitude quaternion is required. Each gyro axis must be below 0.15 rad/s; acceleration magnitude must be within 0.35 m/s² of gravity.
- Pressure must be finite, 30,000–120,000 Pa, and no older than 150 ms. Missing pressure intervals longer than 150 ms interrupt acquisition.
- At least four complete seconds, 100 samples, and eight half-second bins with at least eight inliers each are required. At approximately 30 Hz this normally completes in about 4–5 seconds.
- Existing robust pressure checks are unchanged: 20% trimmed candidate mean, inlier standard deviation at most 15 Pa, at most 5% isolated outliers, and at most 6 Pa difference between the two complete two-second means. Outlier classification uses the existing 15 Pa floor / six robust standard deviations.
- Rejected stable-window candidates advance every half second. Motion/invalid inputs discard the usable interval. An unsuccessful attempt restarts after 20 seconds. Reasons and counters remain available in `height_calibration_status`.

Acceptance explicitly initializes relative height to zero. Physical camera height is relative height plus the configured `height_camera_ground_offset_m`; with an offset of 0.05 m it starts at approximately 0.05 m. No defaults or saved settings change.

## Disarmed tracking and flight freeze

Acceptance now explicitly resets the observer, pressure/filter histories, FLOW filter history, innovation/noise history, outlier candidate and prediction bookkeeping. It establishes `groundConfirmed` from the accepted stationary calibration and enters tracking immediately, without testing the old estimated height.

After acceptance, a five-second PT1 updates the pressure reference toward the pressure represented by the previous accepted median altitude. A double-precision accumulator avoids losing slow sub-Pa changes to float rounding. Existing estimator and FLOW filters follow the gradual reference adjustment; tracking does not snap fused height to zero or reset velocity.

Tracking requires all of:

- DISARMED, confirmed ground evidence, and at least 500 ms stationary confirmation;
- valid IMU younger than 50 ms and previous accepted pressure younger than 150 ms;
- a new pressure interval greater than zero and no longer than 150 ms;
- finite instantaneous relative pressure height and accepted median altitude.

Tracking eligibility no longer requires near-zero height or an airborne-height/noise threshold. Barometric drift alone cannot revoke the accepted ground state. IMU-detected movement revokes ground evidence, preventing a later elevated stationary bench hold from being silently zeroed. Manual calibration or post-flight disarm reacquisition establishes ground again. Stationarity cannot distinguish an undetected perfectly constant-velocity displacement from atmospheric drift; the policy follows the accepted stationary-ground assumption.

A negative barometric excursion may temporarily make the measured relative height negative while the five-second tracker converges. This fix does not clamp height, fabricate a positive camera height, or adapt the reference in flight. A continuing pressure disturbance after arming can still invalidate FLOW's physical-height check; the new regression verifies removal of the stale-state/circular-tracking failure, not immunity to arbitrary in-flight sensor disturbances.

ARM immediately stops tracking and freezes the reference regardless of apparent stationarity. If startup calibration was incomplete, ARM discards the partial window and cannot accept a baseline in flight. DISARM after flight clears the old baseline and runs the complete stationary quality checks again before accepting a new ground origin. Recovery never changes arming state.

`height_calibrate_ground` remains available while disarmed, clears the baseline and restarts the same acquisition. Its armed check now also checks the estimator's own armed context. The startup-done diagnostic records whether calibration has succeeded during this boot; after manual/post-flight reset, baseline validity and calibration state indicate that reacquisition is pending.

## Diagnostics

Both `height_calibration_status` and `height_debug` now include:

```text
startup_ground_calibration_state
startup_ground_calibration_done
ground_reference_tracking_active
ground_reference_frozen
ground_pressure_reference
relative_height
camera_height
```

State reports the acquisition/rejection reason before acceptance; thereafter TRACKING, ACCEPTED, WAIT_GROUND_REACQUISITION or FROZEN. `ground_reference_frozen=1` means armed; check baseline validity separately. Pressure is Pa, heights are metres. FLOW's separately filtered camera height remains in the existing height diagnostics.

FLOW activation is unchanged: AIRMODE OFF retains normal airborne thresholds/dwell; AIRMODE ON bypasses them and can use a valid positive 0.05 m physical camera height. Gains, scale, mapping, FLOW zero calibration, PID, mixer, motor mapping, I2C safety and AIRMODE mixer behavior are untouched.

## Regression and bench checks

New tests cover automatic boot acquisition, motion/noise rejection and retry, two metres of equivalent atmospheric drift over 350 seconds while stationary, camera offset, ARM freeze under changing pressure, DISARM reacquisition, manual recalibration, and interruption of partial acquisition by ARM. Existing elevated-hold tests still verify that loss of ground evidence does not silently zero an elevated plateau.

Native replay checkpoint schema is now 2 and includes the tracking accumulator/flags. The reader accepts schema 1 and initializes those new fields from the recorded baseline. Acquisition-window internals remain outside the checkpoint because native capture requires a valid baseline and aborts on baseline loss/arming. No EEPROM schema changes.

With propellers removed, boot stationary and inspect `height_calibration_status` after about five seconds. Verify baseline valid, startup done, relative height near zero and camera height near the configured offset. Observe tracking while stationary. ARM should show frozen=1 and tracking=0; the exact pressure reference must remain fixed until DISARM. After DISARM, wait for the full calibration window again. Hardware noise may lengthen acquisition; inspect rejection reasons instead of accepting an unstable baseline.

Changed files: `lib/Espfc/src/HeightEstimator.h`, `lib/Espfc/src/HeightReplayCodec.h`, `lib/Espfc/src/Cli.h`, `test/test_height_estimator/test_height_estimator.cpp`, and this document. No firmware flashing.

Validation: `pio test -c test/all_native.ini -e native`: **348/348 passed**, 15 suites. `pio run -e esp32s3`: **passed**; RAM 238,280 bytes (72.7%), flash 1,046,977 bytes (16.0%). Logs: `.pio/ground-all-tests.log`, `.pio/ground-build.log`. The stationary drift regression checks relative height within 0.06 m of zero and physical camera height within 0.06 m of the 0.05 m offset throughout the final settled state. Real-hardware pressure noise and startup settling still require bench verification.


## Acceptance-transition regression

The added regression seeds -0.20 m fused/barometer/FLOW history and contaminated velocity/noise/innovation before acceptance. On the acceptance sample it asserts zeroed observer/filter state, startup done, ground confirmed, tracking active, and valid 0.05 m camera height. It then applies a negative stationary pressure excursion, allows tracking to settle, and runs the real FLOW velocity builder plus VELOCITY_PI for 14 seconds after ARM. Every post-priming sample must retain valid positive camera height and active roll/pitch PI, while the pressure reference remains exactly frozen. Existing elevated-hold regressions now include actual IMU motion to distinguish displacement from stationary pressure drift.

This follow-up changes only `HeightEstimator.h`, height-estimator regression tests and this document. No FLOW activation/controller changes or replay layout changes are needed.

Follow-up validation: **349/349 native tests passed** across 15 suites; **ESP32-S3 build passed**. RAM 238,280 bytes (72.7%), flash 1,046,901 bytes (16.0%). Logs: `.pio/ground-transition-all-tests.log` and `.pio/ground-transition-build.log`. Firmware was not flashed.


---

# Archived source: fe36de3:docs/I2C-SENSOR-SAFETY.md

# I2C sensor freshness and fail-safe report

## Confirmed findings

The ESP32-S3 target selects EspWire software I2C through TargetESP32s3.h and Target.h. Hardware initialization uses the loaded configuration pins and speed. Default pin definitions and configured bus speed are unchanged.

The original gyro driver returned failure without overwriting its vector, but SensorManager still scheduled filtering/control work. The retained gyro sample could therefore be filtered and integrated repeatedly while RC, FLOW, Blackbox and the scheduler continued running. The transient I2C arming-disable flag did not disarm an already armed aircraft.

BusI2C previously ignored the register-pointer write transaction result before requesting data. EspWire clock-stretch waits did not verify that SCL actually rose before accepting ACK/data. Its buffer-drain timeout did not bound the preceding synchronous transfer. The old status routine also contained a non-decrementing loop counter; that routine was not on the previous sensor read path, so it is not established as the cause of this incident.

These are confirmed software defects, not proof of the initiating electrical fault. Noise, pull-ups/rise time, power/ground faults, bus loading and software-I2C preemption remain hypotheses.

The supplied Downloads CSV contains 7,170 rows spanning 9.303744 seconds. Its longest identical three-axis gyroADC run is 31.220 ms at zero; it does not contain the reported 1.39/1.59-second nonzero freezes. This limits what that particular file can corroborate.

## Sensor path

All devices use Device/BusI2C -> Device/I2cTransaction -> EspWire -> esp_twi. Reads now check pointer-write status, exact returned length and every byte before copying a complete sample to the caller. Failed/partial reads leave caller data unchanged. BusDevice bit helpers no longer interpret -1 as success.

| Sensor | Driver and consumer | Freshness publication |
|---|---|---|
| L3G4200D | Device/GyroL3G4200D.h -> Sensor/GyroSensor.cpp | STATUS_REG 0x27 ZYXDA, complete six-byte burst, then stored sampled vector |
| LSM303DLHC acceleration | Device/AccelLSM303DLHC.h -> Sensor/AccelSensor.h | STATUS_REG_A 0x27 ZYXDA and complete six-byte burst |
| HMC5883L | Device/MagHMC5338L.h -> Sensor/MagSensor.h (repository spelling) | Ready/unlocked complete six-byte burst; overflow rejected |
| BMP085/180 | Device/BaroBMP085.h -> Sensor/BaroSensor.h | Accepted finite compensated pressure; temperature/conversion failures counted |

The BMP driver already checked conversion/temperature validity and returned NaN on failure. Its compensation equation is unchanged. The HMC driver previously ignored the burst result; it now checks reads and initialization writes. HMC locked data is drained but not published as fresh.

Each sensor records last successful update, successful sample count, consecutive and total failures, and not-ready count. Not-ready does not refresh the timestamp and is distinct from a transport failure. Equal numerical readings are allowed when hardware reports fresh data.

Data-ready definitions follow the original ST datasheets: [L3G4200D, section 7.9](https://digilent.com/reference/_media/reference/pmod/pmodgyro/stmicroelectronics-l3g4200d-datasheet.pdf), [LSM303DLHC](https://www.st.com/resource/en/datasheet/lsm303dlhc.pdf).

## Safety behavior

- Gyro stale threshold: 25 ms, approximately 20 periods at 800 Hz. No new filtering or PID integration occurs for a duplicate sample sequence. Brief missing updates hold the previous command until the freshness deadline.
- At gyro expiry while armed, latch a sensor fault, invoke normal disarm with FAILSAFE reason, clear control corrections/integrator runtime state, and use the existing disarmed motor-output path. PID gains and motor mapping are unchanged.
- Accel stale threshold: 100 ms. ANGLE operation disarms on stale acceleration. Rate operation with fresh gyro is not directly disarmed by an accel, baro or mag fault.
- Baro and mag freshness thresholds: 250 ms. Stale accel/gyro stop attitude fusion; stale mag is excluded where used. Invalid motion samples propagate to the existing height/FLOW validity handling.
- A motor-output safety interlock also checks freshness. If the producer stops posting events, the consumer checks unsafe state every 2.5 ms while its queue is empty. This cannot protect against a whole-MCU/control-core stall.
- Recovery never resumes flight automatically. Fault acknowledgement requires disarmed state, arm switch OFF and 500 ms of fresh gyro updates without read failures; accel freshness is also required for an accel fault. A later deliberate arm action is required.

Sensor disarm uses the existing disarm infrastructure but does not push into the producer-owned event queue from the consumer core. Blackbox observes mode state normally. RX failsafe phase can remain IDLE: inspect sensor flags and disarm reason rather than assuming an RX failure.

## Bounded recovery

Software-I2C transfers now verify SCL rise, limit clock stretching to approximately 230 us, and have a 2 ms whole-transfer deadline. Register selection and reading are separate transfers, so a complete register read may consume about 4 ms plus preemption/overhead. Timeout releases both lines and reports failure.

Recovery runs only while disarmed, on the bus-owning task between transactions. Three failures trigger eligibility; attempts are at least one second apart, with at most three per continuous outage. One hundred consecutive successful transactions plus fresh gyro reset the attempt budget.

Recovery releases lines, generates up to nine open-drain clock pulses, generates STOP and verifies idle levels. It then checks gyro identity where applicable. It preserves configured pins/speed and does not perform blocking sensor reinitialization. A recovery success indicates released lines and successful identity probe, not guaranteed sensor configuration after a brownout. Missing-at-boot devices are not redetected. Permanent faults require repair/reboot.

Bus health becomes healthy after 100 consecutive successful transactions. Last error is historical and can remain nonzero after recovery. Runtime transaction counters exclude boot detection probes. Error codes: 0 NONE, 1 TX_BUFFER, 2 ADDRESS_NACK, 3 DATA_NACK, 4 BUS_BUSY, 5 CLOCK_TIMEOUT, 6 SHORT_READ, 7 IDENTITY_MISMATCH.

## Diagnostics

`i2c_health` reports per-sensor age, last success, freshness, failure/not-ready counters; bus errors and last address/register; recovery attempts/results; latched faults/trip counts; and the last 16 freshness/recovery transition events. Events use bounded RAM, with no unsolicited Serial output.

To select logging manually (not applied by this change):

```text
set debug_mode I2C_HEALTH
save
```

| Blackbox field | Meaning |
|---|---|
| debug[0] | Gyro age, ms |
| debug[1] | Accel age, ms |
| debug[2] | Baro age, ms |
| debug[3] | Mag age, ms |
| debug[4] | Consecutive gyro failed reads, excluding not-ready |
| debug[5] | Total failed I2C transactions |
| debug[6] | Recovery attempt count |
| debug[7] | Flags below |

Flags: bit 0 gyro fresh; 1 accel fresh; 2 baro fresh; 3 mag fresh; 4 bus healthy; 5 recovery active or attempted within the last second; 6 gyro fault latched; 7 armed; 8 accel fault latched.

Ages/counters saturate at 32767; never-updated ages use 32767. CLI retains full counters. The enum is appended in both ESP-FC and Betaflight definitions; existing enum values and EEPROM layout/version are unchanged. Standard gyro/PID/motor Blackbox fields are unchanged.

## Files changed for this task

Paths relative to repository root; unrelated pre-existing FLOW/height edits are not part of this list.

- `lib/EspWire/src/{EspWire.h,EspWire.cpp,esp_twi.h,esp_twi.cpp}`: verified transfers, deadlines and bus clear.
- `lib/Espfc/src/Device/{I2cTransaction.h,BusI2C.h,BusI2C.cpp,BusDevice.h}`: transactional validation/counters/recovery.
- `lib/Espfc/src/Device/{GyroL3G4200D.h,AccelLSM303DLHC.h,MagHMC5338L.h,GyroDevice.h,AccelDevice.h,MagDevice.h}`: read validity and documented return contract.
- `lib/Espfc/src/SensorHealth.h`: freshness, fault/recovery state and diagnostics.
- `lib/Espfc/src/Sensor/{GyroSensor.h,GyroSensor.cpp,AccelSensor.h,MagSensor.h,BaroSensor.h}`: successful-update accounting and sequence handling.
- `lib/Espfc/src/{SensorManager.cpp,Fusion.cpp,Controller.h,Controller.cpp,Model.h,Actuator.h,Espfc.h,Espfc.cpp,Hardware.h}` and `lib/Espfc/src/Output/Mixer.cpp`: freshness gates, normal disarm/output interlock, recovery service and empty-queue watchdog.
- `lib/Espfc/src/{Cli.h,ModelConfig.h,Blackbox/Blackbox.cpp}` and `lib/betaflight/src/platform.h`: CLI and Blackbox diagnostics.
- `test/test_i2c_health/{test_i2c_health.cpp,twi_fault_test.cpp}`: new regression suite.
- `test/test_gyro_l3g4200d/test_gyro_l3g4200d.cpp`, `test/test_accel_lsm303dlhc/test_accel_lsm303dlhc.cpp`, `test/imu_sources.py`, `test/all_native_sources.py`: driver tests and native build wiring.
- `docs/I2C-SENSOR-SAFETY.md`: this report.

## Validation and hardware procedure

Full native suite: **344/344 passed across 15 suites** using `pio test -c test/all_native.ini -e native`. Coverage includes real driver failure paths, no-data-ready, duplicate samples, exact timeout/wraparound, normal QUADX disarmed outputs, rearm holdoff, secondary-sensor isolation, recovery limits, pointer-write/partial-read failures, and the actual software-I2C implementation under simulated stuck lines/NACK/deadlines. Log: `.pio/i2c-all-tests.log`.

Build target: `pio run -e esp32s3`: **PASS**. RAM 238,280 / 327,680 bytes (72.7%); flash 1,045,429 / 6,553,600 bytes (16.0%). Build log: `.pio/i2c-safety-build.log`. Firmware has not been flashed.

With propellers removed, first verify healthy ages/counters using `i2c_health` and record I2C_HEALTH Blackbox data. Use a controlled fault-injection setup to interrupt sensor communication; verify gyro age reaches the threshold, armed state clears, outputs enter their configured disarmed state, and no stale integration continues. Restore communication, verify no automatic rearm, then switch arm OFF and confirm the fresh-data holdoff. Separately verify secondary sensor failures and bounded disarmed recovery. Do not create uncontrolled powered pin shorts.

Host tests do not establish real interrupt latency, electrical recovery, brownout behavior or flight safety. Logic-analyzer measurements of SDA/SCL and hardware fault tests are still needed. An ADC that returns plausible data with valid ready/ACK signals cannot be identified by transport freshness alone.


---

# Archived source: fe36de3:docs/ITERM-RECOVERY.md

# I-term audit and saturation recovery

Confirmed defect in Control/Pid.cpp: mixer saturation previously froze the
entire I update and its setpoint relaxation filter. An opposing rate error could
not unwind stored I until the saturation flag cleared.

Fix: continue updating the relaxation filter, compute the usual relaxed integral
increment, and while saturated permit only movement toward zero. Clamp at zero
so a large step cannot build opposite-sign integral. Same-sign accumulation and
accumulation from zero remain blocked. Unsaturated accumulation, I limits,
relaxation mode selection, gains, dt and all motor settings are unchanged.
This is conservative recovery using the existing global saturation flag, not
per-axis actuator-aware anti-windup. Relaxation may still reduce the unwind step
according to the configured mode.

Audit: Controller resets inner/outer I when disarmed, and at low throttle with
lowThrottleZeroIterm enabled unless AIRMODE is active. Sensor safety rejection
also clears I. Those paths are unchanged. Reset runs before the normal PID
update, so a disarmed cycle can contain one new integration step, but cannot
accumulate across cycles. AIRMODE intentionally permits accumulation at low
throttle; time spent on the ground can therefore build bias. There is no reliable
landed-state evidence here to justify changing that behavior automatically.

The 141152 onset samples already show oscillation before motor maximum. This
recovery fix is not established as the cause or cure of that onset. Do not infer
excessive I gain solely from an instantaneous I term opposing P; integral bias
and actuator lag can produce this. Logged motor commands are not thrust/RPM.

No gains changed, no firmware flashed. Keep FLOW disabled and idle 1130.
Further onset investigation should separate rate tuning from actuator lag;
replaying recorded gyro can check arithmetic but cannot predict a changed tune's
closed-loop flight response. Do not repeat uncontrolled flights to validate this
recovery-only change.

Validation logs: .pio/iterm-recovery-tests.log and .pio/iterm-recovery-build.log.


---

# Archived source: fe36de3:docs/MOTOR-MAPPING-AUDIT.md

# ESP32-S3 motor mapping audit (2026-10-04)

Scope: current working tree, including earlier uncommitted control changes.
The live mapping below is the user's CLI report and individual motor verification,
not a new hardware read. No flash or aircraft settings were applied.

The ordinary QUADX path has no additional motor permutation. With a valid saved
12,13,21,14 map loaded before startup, the historical 21,14,12,13 map does not
affect that boot. This audit does not establish the cause of the flight departure.

| Logical index | Physical corner (top view, nose forward) | Saved GPIO | Old S3 default | New S3 default |
|---|---|---|---|---|
| motor[0], M1 | right rear | 12 | 39 | 12 |
| motor[1], M2 | right front | 13 | 40 | 13 |
| motor[2], M3 | left rear | 21 | 41 | 21 |
| motor[3], M4 | left front | 14 | 42 | 14 |

## Runtime trace

- `Controller.cpp:197`: rate PID results go into axis `state.output[i]`; thrust
  is assigned separately at line 200. These are axis indexes, not motor indexes.
- `Output/Mixer.cpp:124`: roll/pitch/yaw/thrust become mixer sources. Yaw source
  is `Y = yawPID * (yawReverse ? +1 : -1)`.
- `Output/Mixers.h:92`: ordinary QUADX destinations are RR, FR, RL, FL. Equations
  before limiting are `T-R+P-Y`, `T-R-P+Y`, `T+R+P+Y`, `T+R-P-Y`.
  Here Y means the already sign-adjusted mixer source, not raw yaw PID output.
  With yawReverse=0, raw yaw PID therefore has signs +,-,-,+.
- `Output/Mixer.cpp:153`: contributions accumulate into `outputs[entry->dst]`.
  Collective adjustment, authority scaling and limiting keep the same indexes.
- `Output/Mixer.cpp:285`: `out[i]` is converted into `state.outputUs[i]`.
  The following loop calls `_motor->write(i, state.outputUs[i])`.
- `Output/Mixer.cpp:55`: startup attaches driver channel i to
  `config.pin[PIN_OUTPUT_0+i]`. There is no intermediate pin-order array.
- `EscDriver.h`: ESP32S3 selects `EscDriverEsp32`, four channels.
  `EscDriverEsp32.cpp:102,109,136,187`: attach/init retain i, write stores into
  `_channel[i].pulse`, and RMT TX configuration pairs GPIO with RMT channel i.
  `txDoneCallback:278`, `transmitOne:292` and analog transmission retain that
  channel. DShot RX-channel encoding selects a hardware receive bank, not a
  permutation of TX motors; ONESHOT125 uses the analog path.
- `Msp/MspProcessor.h:1351`: Configurator motor-test values populate
  `outputDisarmed[i]` in received order. The disarmed mixer copies them into
  `outputUs[i]` and the same driver channels. `MSP_MOTOR:1310` reports that order.
  `MSP_SET_MIXER_CONFIG:533` can explicitly change mixerType, not output pins.
- `Cli.h:2160` (motors command): reports configured pin and outputUs at the same
  index. A configuration edited without reboot can differ from already-attached
  driver pins: `save` does not reattach drivers. Reboot applies pin changes.
- `Blackbox/Blackbox.cpp:289`: `motor[i] = clamp(outputUs[i],1000,2000)`.
  Optional digital conversion changes units, not indexes. No motor label mismatch
  was found. Pitch-authority debug M1..M4 also reads outputUs[0..3] directly.
- `Controller.cpp:141,162,164`: FLOW modifies roll/pitch desired angles. Neither
  FLOW nor the controller writes a compensating GPIO/motor permutation.

`QUADX_1234` (`Output/Mixers.h:102`) instead uses FL, FR, RR, RL. It is a separately
selected mixer, not an automatically applied transformation. CUSTOM mixers can
also explicitly choose different destinations. Neither is active with QUADX.
Servo channel selection can route a channel to the servo driver, but is not an
implicit QUADX remap. No motor reordering utility was found in the runtime source.

## Defaults, storage and presets

`Target/Target.h:3` selects S3 before generic ESP32; platformio.ini's esp32s3
environment defines ESP32S3. Generic ESP32 defaults do not combine with S3.

`ModelConfig.h:653` copies ESPFC_OUTPUT_0..3 to PIN_OUTPUT_0..3. The constructor
already sets QUADX at line 805; no mixer change was needed. `Model.h:39` constructs
defaults, then `Model::load:281` loads storage and calls postLoad. `Espfc.cpp:11,19`
loads before serial/hardware/model/mixer initialization. postLoad and sanitize do
not rewrite motor pins. Hardware setup does not rewrite the stored pin array.

| Storage condition on a fresh boot | Result |
|---|---|
| Erased / bad magic | Constructor defaults remain |
| Unsupported version / wrong size | Constructor defaults remain |
| Exact same-target schema 1..6 | Entire saved prefix, including pins and mixer, retained; new tail gets defaults |
| Accepted schema 7 | Saved pins and mixer overwrite defaults |

See `Storage.h:53` for header validation and prefix copying. This is header/size
validation, not a checksum: a corrupt payload with accepted header is not generally
detected. Migration is not a cross-target configuration converter. No new migration,
pin sanitization or saved-config semantics were introduced.

`ModelConfig::devPreset:980` only affects optional modes/scalers/blackbox/protocol.
Its build flags are commented out in this environment. `ModelConfig::brobot:1021`
contains another map but its only startup call is commented out (`Model.h:46`).
CLI `preset brobot` and `preset micrus` only print OK (`Cli.h:1923`); they do not
call those setups. No active startup preset overwrites loaded motor pins.

Explicit CLI edits/load/reset or MSP mixer configuration can change configuration.
Reset/defaults deliberately reconstruct defaults; a previously saved OLD map is
also deliberately preserved if loaded. Neither exception means the old map can
secretly override the correctly saved map on an ordinary boot.

## Repository mapping inventory

Line references describe this audit's source; later edits may move them.

| Map, motor 0..3 | Location / context | Active for this S3 build? |
|---|---|---|
| 39,40,41,42 -> 12,13,21,14 | Target/TargetESP32s3.h:14 (changed) | Constructor defaults only; saved values take precedence |
| 39,40,41,42 | Target/TargetESP32s2.h:10 | S2 only |
| 27,25,4,12 | Target/TargetESP32.h:7 | Generic ESP32 only; outputs 4..7 disabled |
| 2,3,4,5 | Target/TargetESP32c3.h:12 | C3 only |
| 2,3,4,5 | Target/TargetRP2040.h:7 | RP2040/2350 only; outputs 4..7 disabled |
| 0,14,12,15 | Target/TargetESP8266.h:9 | ESP8266 only |
| 1,2,3,4 | Target/TargetUnitTest.h:9 | Native HAL only |
| 14,12,15,0 | ModelConfig.h:1025 brobot | Inactive function; would select GIMBAL if explicitly called |
| 21/14/12/13 | docs/IR-OBSTACLE.md:34 | Historical user wiring description, not executable |
| 5,4,40,41 | docs/pyDrone_dump.txt:184 | Example dump, not loaded automatically |
| 0,14,12,15 | docs/cli.md:119,293,383 | CLI examples, not loaded automatically |
| 15,14,12,0 | docs/cli.md:397 (swap first/fourth of preceding example) | Manual CLI example only |
| 12,13,21,14 | test/test_flow_hold/test_flow_hold.cpp:476 | Persistence fixture, not firmware setup |

The new mapping tests also deliberately contain both the corrected map and the
historical map to verify saved-value precedence. No executable default assigning
21,14,12,13 was found in the pre-change working tree. This is a current repository
audit, not a claim that no historical commit ever contained it.

## Peripheral overlaps: unresolved installed-state check

The four motor pins are distinct. However, correct motor ordering does not prove
exclusive peripheral ownership:

- S3 SPI defaults remain SCK=12, MOSI=11, MISO=13
  (`TargetESP32s3.h:64`). These overlap M1/M2 under the corrected default map.
  `Hardware.h:117` attempts SPI initialization even with I2C sensors.
  `Device/BusSPI.cpp:17` skips it if any bus pin is -1. Hardware probing precedes
  mixer attachment; later RMT attachment is not a general guarantee against use
  of overlapping peripheral pins. Do not interpret this audit as approving an
  otherwise untouched factory configuration for this aircraft.
- S3 UART2 defaults TX=18/RX=17 overlap the user's CURRENT I2C SDA=18/SCL=17 if
  that UART remains enabled on its defaults. `SerialManager.cpp:42,64` skips
  functionMask=0 or both pins=-1. Older supplied wiring documentation describes
  UART2=-1/-1, but the current full dump has not been supplied here.
- S3 I2C defaults are SDA=9/SCL=10, not GPIO21. Generic ESP32 uses SDA=21/SCL=22
  (`TargetESP32.h:59`), but that target is excluded from this S3 build. The user's
  saved SDA18/SCL17 are unchanged.
- No additional S3 target-default assignment to motor GPIO14 or GPIO21 was found.
  IR diagnostic uses GPIO9 with its own admission checks, not a motor pin.
  GPIO12/13's generic-ESP32 peripheral roles do not apply through target selection.
  Arbitrary saved pin edits can still create conflicts; motor-only CLI output
  cannot establish their absence.

Read-only commands to finish the installed-state check (no reset/save required):

```text
build_info
get mixer_type
get mixer_yaw_reverse
get pin
get serial
motors
```

Send the complete results. The already verified individual motor test establishes
the physical corners for the current wiring. A diagram alone would not. No further
flight is required to audit these settings.

## Changes and verification

Only production behavior change: TargetESP32s3.h's four constructor default pins,
39/40/41/42 -> 12/13/21/14. QUADX, FLOW, PID, I2C, SPI, protocol and saved-config
behavior were not edited. SPI/UART conflicts are reported rather than silently
changing unrelated saved or default peripheral settings.

Test support: EscDriver.h's UNIT_TEST-only stub records attached pins and written
pulses. test/all_native.ini adds test/motor_mapping_sources.py, which extracts the
four actual S3 target defines into a forced host header for this suite only.
test/test_motor_mapping/mixer_host.cpp compiles the real mixer with the existing
Windows logger adaptation; its ESC initialization hook performs no hardware work.
test_motor_mapping.cpp tests fresh defaults, rejected storage, schemas 1..7,
deliberately different saved maps, all three axis signs with both yawReverse
settings, and distinct disarmed output values through the actual mixer and driver
recording boundary.

Limits: native tests use host layout/HAL, not ESP32 EEPROM bytes or electrical RMT
emulation. The hardware driver channel-to-GPIO continuation was source-audited;
the S3 build checks compilation. None of these checks prove physical thrust or
stable flight. No extra motor remapping layer was added.

Exact files changed for this audit (earlier unrelated working-tree changes remain):

- `lib/Espfc/src/Target/TargetESP32s3.h`
- `lib/EscDriver/src/EscDriver.h` (UNIT_TEST section only)
- `test/all_native.ini`
- `test/motor_mapping_sources.py` (new)
- `test/test_motor_mapping/mixer_host.cpp` (new)
- `test/test_motor_mapping/test_motor_mapping.cpp` (new)
- `docs/MOTOR-MAPPING-AUDIT.md` (new)

Answers to the two requested questions:

1. Can old 21,14,12,13 influence runtime with correctly loaded saved 12,13,21,14?
   **No, not through any mapping fallback or hidden permutation found here.**
   An explicitly loaded different config or pin edit is a different case.
2. Can the mixer treat GPIO12/13/21/14 as corners other than RR/FR/RL/FL?
   **Not with ordinary QUADX, these pins loaded before driver initialization,
   and the verified physical wiring.** Explicitly selecting QUADX_1234/CUSTOM,
   assigning servo channels, changing wiring/configuration, or editing pins without
   reinitializing the driver invalidates those premises. Peripheral conflicts can
   disrupt signals but do not constitute a hidden corner remapping.

Verification completed:

- `pio test -c test/all_native.ini -e native`: **377/377 passed**, 17 suites,
  including all three new motor-mapping tests. Log: `.pio/motor-mapping-native.log`.
- `pio run -e esp32s3`: **SUCCESS**. RAM 257224/327680 bytes;
  flash 1064173/6553600 bytes. Log: `.pio/motor-mapping-build.log`.
- Build source identity: `275fa0f705d77fea`. Artifact:
  `.pio/build/esp32s3/firmware.bin`. Nothing flashed.
- Changed tracked source files pass `git diff --check`.


---

# Archived source: fe36de3:docs/MOTOR-OUTPUT-AUDIT.md

# ESP32-S3 motor-output audit

Path: Mixer::writeOutput -> EscDriverEsp32::write -> per-channel command ->
RMT tx-end callback -> transmitOne -> writeAnalogCommand -> transmitCommand.
ONESHOT125 async mode makes apply() a no-op. CONTROL_TIMING motor_update_dt is
therefore software command publication timing, not pulse timing.

Configured 2000 Hz means 500 us of programmed RMT high+low duration, plus ISR
restart latency. Channels start independently and are not phase synchronized.
Every channel uses identical conversion. With divider 4 and the driver's 80 MHz
clock calculation, one tick is 50 ns. 1000 -> 2500 ticks /125 us; 1130 -> 2825
ticks /141.25 us; 1500 ->3750 ticks /187.5 us; 2000 ->5000 ticks /250 us.
Frame total is10000 ticks; current configuration does not overflow 15-bit halves
or request negative low time. Increasing commands increases high duration.
No conversion or motor mapping defect was established for this configuration.
These are source-derived expected values, not electrical measurements.

Confirmed concurrency defect: plain int32_t pulse was written by the control task
and read by the RMT callback without synchronization. Replaced with atomic int32_t
and relaxed loads/stores; no other data is published through this value.
Compile-time ATOMIC_INT_LOCK_FREE check excludes a locking ISR implementation.
Aligned scalar hardware access may already have behaved correctly; this defect
is not proven to explain the flight failure. Per-channel atomicity does not make
all four commands one simultaneous transaction or synchronize pulse phases.

Limits: independent callback restart can add jitter; native tests use a host ESC
stub and cannot verify the RMT electrical waveform. Driver initialization return
codes are not comprehensively propagated. Other protocol/rate combinations may
exceed RMT duration limits; this audit does not certify them. No speculative
protocol, scheduling, gain or motor direction change was made.

Plan: use this build for props-off startup/stop regression only; keep FLOW off,
idle1130, existing protocol and gains. Do not interpret a successful build as a
hover fix. Physical command timing and motor response remain unmeasured. If no
measurement equipment is available, further flight-tuning changes remain
experimental; logs cannot identify proprietary ESC dynamics uniquely. Do not
repeat uncontrolled flight to test this concurrency-only change.

Validation logs: .pio/motor-output-audit-tests.log and
.pio/motor-output-audit-build.log. No firmware flashed.

ESP32-S3 build SUCCESS, source_id=e1766df0b3862013. Native suite completed successfully; host tests do not exercise the ESP32 RMT ISR.


---

# Archived source: fe36de3:docs/RATE-MOTOR-CHAIN-AUDIT.md

# Common roll/pitch/yaw control and motor-command audit

Completed 2026-10-05 using the seven 20261004_205642 CSV exports and the current
working-tree source. This is a software command-path audit, not an ESC response
measurement. No firmware, gains or aircraft settings were changed or flashed.

## Source trace

`Controller::update` accepts a new filtered gyro sequence, checks sensor health,
and supplies elapsed sample time to all three inner PIDs. First/invalid intervals
use the nominal interval. `outerLoop` builds desired rates; ANGLE additionally
uses roll/pitch attitude error. FLOW adds roll/pitch attitude offsets only where
ANGLE injection is active. `innerLoop` uses the same `Pid::update` implementation
on roll, pitch and yaw, then multiplies the clamped result by TPA.

In `Control/Pid.cpp`: P follows setpoint minus gyro (with P filtering); I integrates
the relaxed error times dt; D uses negative measured-rate derivative; F uses the
setpoint derivative. The summed output is clamped to +/-0.66 by the configuration
in `Model::begin`. Stored I has a separate limit. Saturation permits unwinding
existing I but blocks growth/crossing zero. The saturation flag is global across
axes and comes from the previous mixer update, not per-axis measured actuator
authority. This is a limitation, not proof that it caused the recorded departure.

TPA in this source multiplies the whole returned PID output, including I/F, even
though the Blackbox compatibility header advertises a PD TPA mode. Blackbox logs
the individual PID terms *before* output clipping and TPA. Do not demand numerical
equality between the logged P+I+D+F and motor differential without accounting for
these transformations. This audit does not change that established behavior.

Ordinary QUADX maps motor destinations directly to configured output channels.
Yaw is sign-adjusted by yawReverse before mixing. Collective shifting and uniform
axis scaling can reduce authority without changing motor indexes. In the current
QUADX branch these operations are not enabled exclusively by AIRMODE. AIRMODE
still changes low-throttle I reset behavior and is gated by its throttle latch.

`Mixer::writeOutput` maps [-1,+1] to configured analog motor range 1130..2000.
The ESP32 driver stores each channel command and generates the analog waveform.
With asynchronous ONESHOT125, software writes and physical pulse generation are
different events. Neither the software apply timestamp nor Blackbox motor[] is
an RPM measurement. The proprietary motor controllers' interpretation and dynamic
thrust response cannot be verified from these exports.

## Logged command-path check

Tool: `tools/audit_rate_motor_chain.py`; full results: `rate-motor-205642.json`.
Assumptions: ordinary QUADX, analog motor range 1130..2000, yawReverse=0, as reported
by the user. The inverse mixer recovers roll/pitch/yaw components from all four
motor commands and restores raw PID yaw convention. A common collective cancels.

Only finite armed rows in the explicitly selected early windows are included.
The windows are relative to the first CSV row, not synchronized liftoff/impact.
Rows with |PID sum|<10 logged units or |recovered axis command|<0.01 are excluded
from sign comparison to avoid zero/quantization ambiguity. Fractions are per
recorded row, not time-weighted and not percentages of all flight time.

| Export | Window (s) | PID-to-motor sign agreement, roll / pitch / yaw | At least one motor at maximum, rows |
|---|---|---|---|
| base | 8.7–9.8 | 100% / 100% / 100% | 13.6% |
| (1) | 3.0–4.0 | 100% / 100% / 100% | 15.7% |
| (2) | 3.0–4.0 | 100% / 100% / 100% | 16.0% |
| (3) | 2.7–3.7 | 100% / 100% / 100% | 0% |
| (4) | 2.2–3.2 | 100% / 100% / 100% | 51.6% |
| (5) | 3.0–4.0 | 100% / 100% / 100% | 15.3% |
| (6) | 2.2–2.8 | 100% / 100% / 100% | 47.2% |

These figures show no sign inversion introduced between PID sum and motor commands
in the compared rows. They do not prove equal amplitudes, zero latency, correct
physical motor rotation, or that every unexamined row behaves identically.
Touching the motor ceiling does not alone prove that requested torque was lost:
collective shifting may retain the differential. The lower motor limit, PID clamp
and axis scaling are separate constraints.

With neither ANGLE nor AIRMODE in export (3), the selected pitch rate error RMS is
56.0 deg/s and no motor reaches maximum. The common-loop oscillation therefore
cannot be explained solely by ANGLE, FLOW, or upper motor-command saturation.
In that window PID sum opposes P on 20.3% of the rows with |P|>=10. This is an
observation, not a requirement that sum must always have P's sign: integral trim
and derivative damping can legitimately oppose instantaneous P.

The earlier point samples establish integral dominance around some reversals:
export (2), 3.541 s, P=+19, I=-146, D=+7, with pitch rate=-23 deg/s and request=0.
The motor differential follows the resulting negative sum, not a different sign
introduced by the mixer. No new code defect is established by this alone.

## What can be done next

1. Keep the verified motor mapping. Replace the damaged/melted propeller and fix
   the battery/ESP assembly if those known mechanical issues remain. Otherwise
   repeated tuning trials confound the physical plant with controller behavior.
2. Verify the common rate loop before tuning ANGLE or FLOW. Separate initial
   departure from impact, match a video to its log, and compare like throttle/
   operating conditions. Current records are not a controlled A/B experiment.
3. Electrical command verification requires measuring the command input relative
   to its ground. Physical response delay additionally requires synchronized RPM
   or thrust measurement. A single oscilloscope trace of the yellow wire cannot
   supply mechanical delay. A propeller-free RPM measurement can assess unloaded
   starting/response, but does not validate loaded flight response. Do not infer
   exact ESC delay from closed-loop PID/gyro correlation.
4. Until that measurement is available, describe the issue as common-loop
   oscillation with possible tuning/actuator/mechanical contributions. Do not
   disable integral action or choose new gains solely from the sign percentages.
   A controlled tuning procedure needs sound hardware and a safe test setup;
   this report does not request another uncontrolled indoor takeoff.

Example rerun from the repository root:

```powershell
python tools/audit_rate_motor_chain.py 'C:\Users\CSOMA-TLAPTOP\Downloads\BTFL_BLACKBOX_LOG_20261004_205642.BBL (2).csv' --start 3 --end 4
python -m unittest discover -s test/host -p test_rate_motor_chain.py
```

Verification: three Python unit tests passed, covering inverse QUADX with both yaw
directions and shifted collective, equal motors, and invalid normalization range.
All seven selected log windows processed successfully. Native firmware tests and
S3 build were not rerun because no firmware or build configuration changed.


---

# Archived source: fe36de3:docs/RATE-OSCILLATION-ANALYSIS.md

# Existing-flight oscillation analysis

Read-only analysis; no firmware/gain changes or flashing. Reproduce with
`python tools/analyze_rate_oscillation.py CSV --start START --end END`.
Times are relative to first CSV row. Windows selected from previously reviewed
initial departures, not an automated flight/impact classifier.

141152 base, 5.1?5.9 s: 448 rows. Dominant positive roll peaks separated by
0.41 s (~2.44 Hz); pitch peaks 0.42 s (~2.38 Hz).
144303 base, 3.2?4.3 s: 616 rows. Pitch positive peaks separated by 0.54 and
0.50 s (~1.85?2 Hz). Only one selected roll peak: no roll frequency estimate.
Short nonstationary windows contain only one/two periods, so these are rough
cycle measurements, not a precise natural frequency or frequency-response model.
Peak selection uses 10 ms means, local 5-bin maxima >15 deg/s and strongest-first
150 ms separation; those choices intentionally suppress small local maxima.

Sum P+I+D+F opposes P on 21.9% roll /37.5% pitch recorded rows in the first
window and11.4%/20.5% in the second. This measures logged-row occupancy and is
not proof that I alone causes the departure. Prior trace gives explicit examples
where I outweighs braking P.

PID-sum vs future gyro correlation over 0?200 ms: first window roll r=.979 at
180 ms, pitch r=.836 at150 ms; second roll .761 and pitch .856 both at200 ms.
Boundary maxima, periodic ambiguity, closed-loop feedback and changing amplitude
prevent interpretation as physical actuator delay. Gyro rate also integrates
angular acceleration; command-to-rate phase is not solely ESC lag. Do not use
these numbers to configure a compensation delay or tune a motor model.

Conclusion: low-frequency growing oscillation remains despite prior bounded
software fixes. Evidence supports investigating integral contribution and total
loop lag, not an established new coding defect. No arbitrary PID retune applied.

Plan:
1. Keep FLOW disabled; preserve verified motor mapping, idle1130 and protocol.
2. Treat the next gain change as an experiment, not a fix: reduce roll/pitch I
   together as one hypothesis while holding P,D,filters and angle gain fixed;
   choose numerical values only with a controlled validation arrangement.
3. Compare onset, rate amplitude growth and motor saturation at matched conditions;
   retain the existing rollI70/pitchI50 as rollback values. Ground/unloaded motor
   tests cannot validate this. Existing CSV replay cannot predict a new closed-loop
   flight trajectory or guarantee a safe gain.
4. User has no test stand or scope. Seek supervised testing with appropriate
   equipment before another uncontrolled flight; repeated unchanged flights add
   risk without resolving actuator identification. No additional timing dumps or
   disassembly requested.

The analyzer was run successfully on both windows. Native/ESP32 builds were not
rerun because this change adds only an offline script and report.
