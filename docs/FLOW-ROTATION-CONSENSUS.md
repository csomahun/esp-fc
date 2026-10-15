# FLOW rotation consensus and independent validation

Measurement-only workflow, 2026-10-14. Nothing is flashed, applied or saved.
The startup bias algorithm, control gains, signs, scales, PID, mixer, motors,
AltHold, ToF, receiver and Blackbox layouts are unchanged by this task.

## Audit and supplied hardware results

`FlowRotationCapture::fitRotation` fits corrected counts against both integrated
Roll and Pitch increments, without an intercept. Each capture must excite both
axes independently. Similar coefficients do not establish that translation was
absent, or that the matrix is physically correct.

| Capture | Accepted / total | R2 X | R2 Y | Excitation condition |
|---|---:|---:|---:|---:|
| A | 246/250 | .7554753 | .5662189 | 3.701608 |
| B | 246/250 | .6386895 | .6059966 | 2.060640 |
| C | 250/250 | .6057010 | .5620602 | 2.538427 |
| D | 244/250 | .6990354 | .7445646 | 2.652543 |
| E | 240/250 | .5824126 | .6843772 | 2.433117 |
| F | 242/250 | .6590835 | .7293818 | 2.020807 |
| G | 244/250 | .4635419 | .5860690 | 1.346984 |

**Both R2 values fail the existing >=0.8 requirement in every capture.** Counts
and reported condition pass; the supplied summaries do not independently expose
all timing/excitation gates. The old final reason establishes arrival at the R2
check. RMS residuals and cross-term percentages were diagnostics, not separate
acceptance thresholds. Condition 978 fails the unchanged <=100 gate. None of
these seven fits becomes eligible merely by averaging them.

Retained individual gates:

- >=25 usable rows; rejected <=floor(accepted/4).
- Finite increments/counts/dt/attitude; calibrated bias, reliable FLOW timing and
  gyro coverage; 0.005 <= dt <=0.120 seconds; each attitude axis <=0.349066 rad.
- Roll and Pitch RMS increments each >=0.002 rad/frame.
- Positive normal-matrix determinant; eigenvalue condition <=100.
- Frame-dt coefficient of variation <=0.3.
- Finite coefficients, magnitude <=100000 counts/radian.
- R2 >=0.8 independently for X and Y; finite residual statistics.
- No buffer overflow or configuration change.

The new GATES line exposes these checks individually. Residual and cross-term
absolute limits explicitly say NONE. NaN attitude is now rejected explicitly;
previous comparisons alone could admit NaN. Bias must remain valid throughout
all rows. Early capture refusal requires calibrated bias, no ongoing calibration,
fresh valid IMU (<50 ms), live FLOW (<120 ms), disarmed state and no ARM request.
No bias algorithm or optical quality threshold was relaxed.

## Bounded history and consensus

`FlowRotationConsensus` stores eight fit summaries in a ring in RAM, including
rejected fits for diagnosis. It does not allocate another full raw capture buffer.
History resets on reboot or `flow_rot_history reset`. Context includes settings
revision, exact bias values and calibration-attempt epoch; a change requires an
explicit history reset. Duplicate/overlapping capture intervals are refused.
Rejected fits consume ring slots but never contribute coefficients.

At least five individually eligible captures are required. For each coefficient:

1. Compute median and median absolute deviation (MAD).
2. Require consistent signs across ALL eligible fits, before removing outliers.
3. Require consistent dominant input per output row, with different dominant
   inputs for the two rows. No particular signs or diagonal orientation are assumed.
4. Reject a whole fit if any coefficient deviates from its median by more than
   max(3*1.4826*MAD, 15% of that row's dominant median magnitude).
5. Require >=4 retained fits and <=20% outliers. Recompute medians on retained fits.
6. Require every retained coefficient's full range <=15% of its row's dominant
   median magnitude, including cross terms. This avoids dividing by tiny cross terms.
7. Require eigenvalue condition of K-transpose*K <=100 (singular-value ratio <=10).
   This is a different condition from the gyro excitation matrix.

Five captures permit one excluded outlier while retaining four independent fits.
The 15% repeatability screen is a provisional conservative engineering criterion,
not a manufacturer specification or a value fitted to make the supplied data pass.
The MAD multiplier targets gross outliers; the final range screen prevents a broad
MAD from declaring inconsistent coefficients stable. The matrix condition rejects
near-singular consensus geometry. No criterion substitutes for physical validation.

Reports include coefficient median/min/max/range/MAD, normalized spread, retained
R2/RMS/condition ranges and explicit eligibility reasons. Early rejection reports
may contain default/unavailable statistics: use eligibility/counts, never a zero
placeholder as measured agreement.

## Independent hold-out and recommendation

`flow_rot_consensus_validate 10` freezes the current eligible median matrix and
history generation, then records a NEW capture. It never adds that capture to
training. Validation computes corrected counts minus frozen-K times gyro increments;
it does not refit coefficients to improve the result. The same individual gates,
including both R2 >=0.8, must pass. New training, recalibration, configuration change,
cancellation or a failed hold-out invalidates recommendation readiness.

The report also gives residual RMS, R2 and excitation for scheduled Roll seconds
1-4 and Pitch seconds 5-8. These are operator-labelled temporal windows, NOT inferred
motion segmentation. Undefined phase R2 is NaN. A whole-window PASS does not prove
that the operator performed the scheduled segments correctly.

Only `flow_rot_consensus recommend`, after consensus and independent hold-out PASS,
prints the four existing `set flow_rot_*` commands. It never executes them, enables
compensation or saves EEPROM. Similarity and hold-out statistics still cannot detect
translation systematically correlated with rotation without an external reference.

## CLI and propeller-off procedure

Remove propellers, remain disarmed, disable FLOW corrections for the bench session.
Keep the validated bias workflow and all gains/signs/scales unchanged. Use a fixed,
textured surface and useful measured height; minimize translation about the sensor.

```
build_info
flow_calibration_status
flow_bias_validate 5
```

After completion, query `flow_bias_validate`; require valid calibration and PASS.
Then:

```
flow_rot_history reset
flow_rot_capture 10
```

For EACH ten-second capture: seconds 0-1 still; 1-4 gentle Roll back/forth; 4-5
near-level pause; 5-8 gentle Pitch back/forth; 8-10 still. Stay inside 20 degrees,
use independent segments, and avoid moving the sensor across the floor. Wait for
the entire dump to finish. Save the raw FLOWROT rows AND FIT/GATES summary. Repeat
at least five times; poor individual fits remain rejected. Do not force PASS by
increasing thresholds or inventing coefficients.

```
flow_rot_history
flow_rot_consensus
flow_rot_consensus_validate 10
```

Only start validation once candidate_eligible=1. Perform the same scheduled motion
on this new capture; after the dump:

```
flow_rot_consensus recommend
```

Review results before manually considering the printed settings. Repeat independent
hold-outs for confidence. After any manually installed matrix, verify pure rotation
leaves small translation residuals, then repeat labelled translation in four
directions at different heights/speeds. Correct signs, measured scales, bias,
coverage, acceptable timing and stable basic attitude/thrust remain prerequisites
before flight use. This work does not establish FLOW hold or VELOCITY_PI flight
stability. Existing AltHold needs independent validation.

Commands added: `flow_rot_history [reset]`, `flow_rot_consensus [recommend]`,
`flow_rot_consensus_validate 10`. Existing capture/cancel/status remain; a single
fit no longer prints immediately applicable settings. Each capture still needs
both axes; only completed eligible summaries are combined across captures.

## Offline analysis

```
python tools/analyze_flow_rotation.py run1.txt run2.txt run3.txt run4.txt run5.txt --holdout new.txt --recommend
```

Use complete saved raw capture logs from the SAME boot/context in acquisition
order. History-only summaries or old logs missing revision/bias_epoch metadata
cannot establish independent compatible datasets. The standard-library analyzer
uses the same least-squares, row gates, median/MAD, outlier and hold-out equations.
It reports per-capture and consensus statistics; it does not connect to hardware.
It cannot infer optical exposure latency, sensor quality or physical translation.
JSON diagnostic NaN/Infinity represent undefined statistics, not measurements.
Firmware additionally reports scheduled phase residuals; offline validation is
whole-window. Rounded text can differ slightly near numerical gate boundaries.

## Files and verification

Runtime diagnostic changes: `FlowRotationCapture.h`, new `FlowRotationConsensus.h`,
and CLI integration in `Cli.h`. Tests: `rotation_consensus_tests.h` and velocity
runner; offline tool and `test_analyze_flow_rotation.py`. No EEPROM/schema changes.
Other dirty worktree files predate this task.

Verification results are recorded below after the final build.

Final verification (2026-10-14):

| Check | Result |
|---|---|
| Complete native suite | 382/382 PASS |
| Rotation offline analyzer | 8/8 PASS |
| Existing axis offline analyzer | 6/6 PASS |
| ESP32-S3 release build | SUCCESS |
| Static RAM | 241208 / 327680 bytes; +1696 versus preceding 239512-byte build |
| Flash | 1086545 / 6553600 bytes; +10744 versus preceding 1075801-byte build |
| Cli::execute Xtensa frame | 912 bytes / 1536-byte budget |
| git diff --check | PASS (existing line-ending warnings) |
| Upload / motor activation | None |

Native groups cover stable fits, extreme outlier exclusion, sign/dominance
inconsistency, singular fit rejection, duplicate/context rejection, invalid-bias
start refusal, independent hold-out PASS/FAIL, unchanged configuration memory,
finite attitude and output capacity. Existing persistence, bias, DIRECT, PI,
AltHold, mixer and motor regressions remain passing. The consensus class has no
EEPROM or controller mutation API. Host tests cover parser completeness/context,
fit recovery, outliers, signs, duplicate history and independent hold-out behavior.

Commands: `pio test -c test/all_native.ini -e native`, `pio run -e esp32s3`,
`python tools/test_analyze_flow_rotation.py`, `python tools/test_analyze_flow_axes.py`,
`tools/check_cli_stack.py` against the final ELF, and `git diff --check`.
Logs: `.pio/rotation-consensus-tests.log`, `.pio/rotation-consensus-build.log`.
The stack check measures the dispatcher frame, not total task stack depth.
Hardware timing, physical accuracy and airborne behavior remain unverified.

## Segmented rotation capture — 2026-10-14

The optional segmented workflow permits physical repositioning between two active
windows. Normal `flow_rot_capture 10` and normal ten-second hold-out retain their
whole-capture fitting behavior and gates. Controller behavior, bias calibration,
PID, mixer, motor PWM, signs/scales, gains, EEPROM and Blackbox are unchanged.

Exact new syntax:

```
flow_rot_capture 14 SEGMENTED
flow_rot_consensus_validate 14 SEGMENTED
```

`SEGMENTED` is explicit and case-sensitive; its duration must be exactly 14.
Translation capture does not accept this mode. No interactive prompts or output
are generated during sampling. The schedule is printed at the beginning; raw
rows, segment diagnostics and fit summary are dumped afterward.

| Time since capture start | Label | Fit contribution |
|---|---|---|
| [0,1) seconds | STILL | None |
| [1,4) | ROLL_FIT | Eligible complete intervals only |
| [4,7) | TRANSFER_IGNORED | None; repositioning permitted |
| [7,8) | SETTLE_IGNORED | None; stationary verification |
| [8,11) | PITCH_FIT | Eligible complete intervals only |
| [11,14) | STILL | None |

Phase times use unsigned microsecond differences from the capture start, including
clock wraparound. The received frame endpoint AND `intervalStartUs` must belong
to the same active window, with interval duration >0 and <=120 ms. A frame ending
exactly at 1 or 8 seconds whose interval starts earlier is ignored; a frame ending
at 4 or 11 seconds is ignored too. This deliberately discards boundary-crossing
counts instead of assuming that their optical displacement belongs to one phase.
Host endpoints remain host timestamps, not proven optical exposure timestamps.

`activeRow` is shared by normal-equation accumulation, residual/R2 calculations,
excitation, timing variability and hold-out residuals. Ignored rows are excluded
from both accepted AND rejected fit counts. Thus large transfer optical counts,
gyro increments or tilt cannot improve excitation, worsen R2 or affect coefficients.
Both active windows must contribute usable rows; otherwise `missing_active_window`
rejects the fit. No new leakage acceptance threshold is imposed.

Global safety/context checks remain active during repositioning: ARM or an ARM
request terminates the capture; lost bias validity, recalibration epoch, settings
revision or exact bias change terminates collection. Such context failures are
not treated as ordinary ignored motion. Overflow remains a capture integrity
failure. These checks never apply coefficients or change the bias.

### Deterministic settle gate

The 7-8 second interval must be stationary. Failure ends collection at the first
service at/after 8 seconds with `pitch_settle_failed`, keeps the already collected
rows for diagnosis, and excludes the incomplete capture from eligible training.
There is no delayed start or implicit duration extension.

The existing `MotionEstimator::stationary(now)` supplies:

- valid finite IMU, age <50 ms;
- full three-axis gyro vector norm <=0.05 rad/s;
- acceleration magnitude within gravity +/-0.5 m/s2.

Each Euler angle must remain within 0.035 rad of its first settle observation,
using wrapped differences, matching the existing calibration stationarity concept.
Every serial-service observation during the settle window is checked; a detected
motion/invalidity latches failure. First/last IMU-service coverage must be within
50 ms of the window boundaries, and service gaps must remain <50 ms.

FLOW settle observations require calibrated bias, reliable FLOW and gyro timing,
finite 5-120 ms frame dt, first/last coverage within 120 ms of the settle boundaries,
and no FLOW gap >=120 ms. At least two distinct frames are required (the gap and
boundary coverage checks effectively require coverage throughout the second).
These limits reuse existing IMU/FLOW freshness and attitude tolerances. They do
not prove absence of constant translation; the fixture and viewed surface must
actually remain stationary. Optical magnitude during transfer is not a settle test.

### Output and history

Segmented raw FLOWROT rows append:

```
mode=SEGMENTED elapsed_us=... interval_start_us=... phase=... fit_window=0|1
```

`fit_window=1` means temporal inclusion, not that other row validity gates passed.
The existing raw/bias/corrected counts, gyro increments, attitude and timing fields
remain present, including transfer rows. `FLOWROT SEGMENTS` reports stored/ignored,
transfer/settle ignored counts, final used count, settle result and abort reason.
`FLOWROT PHASE` separately reports each active window's total/used/rejected rows,
Roll/Pitch RMS excitation, leakage ratio, timing/bias/attitude status and
`leakage_limit=NONE`. The Pitch phase's leakage is Roll RMS / Pitch RMS; Roll uses
the converse. Undefined ratios are NaN. Endpoint-window totals include excluded
boundary intervals, so phase rejected counts include those intervals; the global
fit rejected count only includes temporally eligible but unusable rows.

`FLOWROT FIT` and history retain `mode=NORMAL|SEGMENTED`, stored count, capture ID,
revision, bias epoch and exact bias. Existing per-fit condition and timing metrics
remain. Rejected segmented fits are retained diagnostically but never contribute
to consensus. Normal and segmented eligible fits may share history when context
matches: the physical 2x2 model, units and all quality thresholds are identical.
The median/MAD/outlier/repeatability consensus algorithm is unchanged.

Segmented hold-out freezes the existing matrix, checks settle and fits no new
coefficients. Only active windows contribute prediction R2/RMS. Scheduled phase
residuals now use exactly 1-4 and 8-11 seconds. Hold-out never enters training.
A failed hold-out cannot unlock `recommend`; both X and Y still require R2 >=0.8.
Nothing is automatically applied, enabled or saved.

### Buffer and runtime impact

Normal/translation captures retain their 256-full-sample limit. Segmented capture
stores up to 384 compact rotation rows inside the SAME original byte-storage
reservation, rather than allocating 384 full estimator snapshots. A compile-time
size assertion enforces this. The compact representation preserves every rotation
log/fit input, including ignored motion; unused height/velocity-estimator fields
are not stored for segmented capture. Access uses memcpy into typed values, avoiding
alignment and inactive-union assumptions. At approximately 25 Hz, 14 seconds gives
about 350 rows. Higher rates can exceed capacity; overflow rejects instead of
silently dropping data. No new sensor task or I2C operation is added.

Sampling adds bounded phase/context checks and compact copies. Fits/statistics and
output occur after capture or explicit disarmed diagnostics. Native tests cannot
measure hardware scheduling impact. The initial full-buffer expansion exceeded
the target DRAM linker region; it was replaced by buffer reuse before final build.

### Offline comparison

```
python tools/analyze_flow_rotation.py seg1.txt seg2.txt seg3.txt seg4.txt seg5.txt --holdout seg_check.txt --compare --recommend
```

The parser verifies phase/inclusion metadata, stored row count, complete context
and the firmware's settle result. It reconstructs interval inclusion from timestamps
rather than trusting `fit_window` blindly. A failed or missing settle report cannot
produce eligible output. The CLI logs do not contain every IMU-service observation,
so offline analysis consumes the explicit firmware settle verdict rather than
claiming to independently reconstruct that continuous check.

`--compare` reports `normal_whole_capture_fit` and
`segmented_active_window_fit`. The former is a diagnostic counterfactual using
all stored rows with the ordinary row gates; it cannot become an eligible segmented
candidate. A poorer whole-window fit supports a contamination hypothesis but does
not prove that hand translation, rather than timing/optics, caused the difference.
Same-boot/context and complete raw logs remain required. Matrix equations and
R2 >=0.8 are unchanged. Floating-point text rounding can affect boundary cases.

### Exact propeller-off hardware procedure

1. Remove all propellers, stay disarmed with ARM request off, and keep FLOW control
   disabled for this bench measurement. Complete normal startup bias calibration
   on a stationary textured scene and independently verify it with
   `flow_calibration_status`, `flow_bias_validate 5`, then `flow_bias_validate`.
2. Arrange stable Roll and Pitch supports that allow rotation near the FLOW sensor
   center without blocking its view. Keep the surface and illumination unchanged.
3. Run `flow_rot_history reset`, then `flow_rot_capture 14 SEGMENTED`.
4. Seconds 0-1: still. Seconds 1-4: gentle Roll-only oscillation in the Roll support.
   Seconds 4-7: pick up/reposition into the Pitch support. Seconds 7-8: hands off,
   genuinely stationary. Seconds 8-11: gentle Pitch-only oscillation. Seconds
   11-14: hands off. Keep active-window attitude inside the existing 20-degree
   bounds and sensor translation minimal. The transfer interval alone permits
   arbitrary repositioning; it does not permit settings/bias changes or arming.
5. Wait for the complete dump. Save raw rows AND SEGMENTS/PHASE/FIT/GATES outputs.
   If settle fails, improve the transfer/support procedure; do not shorten or
   bypass the stationary check. Repeat until at least five individually eligible
   captures exist. Lowering R2 or forcing an excitation value is not part of this.
6. Inspect `flow_rot_history` and `flow_rot_consensus`. Only when
   `candidate_eligible=1`, run `flow_rot_consensus_validate 14 SEGMENTED` on a new
   independent performance of the same schedule.
7. Only after hold-out PASS, run `flow_rot_consensus recommend`. Review the printed
   settings; they have NOT been applied or saved. Repeat independent checks and
   subsequent pure-rotation/labelled-translation validation before flight use.

This change supplies a cleaner measurement opportunity, not a claim that the
matrix or FLOW controller is flight-proven. Existing basic attitude/thrust and
horizontal velocity-estimator prerequisites still apply.

### Segmented implementation files

- `FlowRotationCapture.h`: phase masks, settle gate, compact buffer, fit selection,
  per-phase/raw diagnostics and fixed-matrix residual selection.
- `Cli.h`: explicit syntax/schedule, existing-service settle/context checks and
  segmented history metadata.
- `FlowRotationConsensus.h`: capture mode/count metadata and hold-out phase windows;
  no consensus algorithm change.
- `tools/analyze_flow_rotation.py`, `tools/test_analyze_flow_rotation.py`:
  segmented decoding, active-only fitting and optional comparison.
- `test/test_flow_velocity/segmented_rotation_tests.h` and its runner.

Final segmented verification follows below.

| Final segmented check (2026-10-14) | Result |
|---|---|
| Complete native suite | **387/387 PASS** (five new test groups) |
| Rotation offline analyzer | **12/12 PASS** (four new groups) |
| Existing axis offline analyzer | **6/6 PASS** |
| ESP32-S3 build | **SUCCESS** |
| Static RAM | **241320 / 327680 bytes**, +112 versus previous 241208 |
| Flash | **1090781 / 6553600 bytes**, +4236 versus previous 1086545 |
| Actual Xtensa Cli::execute frame | **912 / 1536 bytes** |
| git diff --check | PASS; existing line-ending warnings only |
| Firmware upload / settings save / motor activation | None |

Tests cover clean active segments with huge transfer motion, degraded whole-window
R2, absent axis excitation despite transfer excitation, exact boundary exclusion,
compact-row preservation, microsecond wraparound, settle motion/attitude/timing
failure, missing settle coverage, bias/revision/epoch changes, ARM, unchanged R2
gates on each axis, eligible/ineligible history, segmented fixed-matrix hold-out
PASS/FAIL without history insertion, duration validation and normal capture
regressions. Existing save/load and all control regressions remain passing.
The diagnostic code does not call settings or EEPROM writes.

Logs: `.pio/segmented-tests.log`, `.pio/segmented-build.log`.
Commands: `pio test -c test/all_native.ini -e native`, `pio run -e esp32s3`,
`python tools/test_analyze_flow_rotation.py`, `python tools/test_analyze_flow_axes.py`,
`python tools/check_cli_stack.py --objdump <Xtensa objdump> --elf .pio/build/esp32s3/firmware.elf`,
and `git diff --check`. The dispatcher stack frame is not the total nested task
stack requirement. No hardware timing, optical accuracy or flight result is claimed.

## Settle failure audit and boundary fix - 2026-10-14

This follow-up does NOT identify which hidden gate rejected the supplied hardware
run. The old log contains small Roll/Pitch rates and stable attitude, but not full
three-axis gyro norm, acceleration magnitude, IMU freshness or service-gap history.
The old `_settleBad` boolean collapsed all these causes. Its value and the final
`pitch_settle_failed` cannot reconstruct the originating branch. Operator movement
is not assumed. FLOW timestamps around 7.03 through 7.99 seconds satisfy the
reported FLOW endpoint coverage bounds if those observations were counted.

Two code defects were identified independently of that missing hardware evidence:

1. FLOW settle handling selected a row by endpoint phase alone. An interval such
   as 6.99-7.03 seconds could carry transfer timing/coverage invalidity and set
   `_settleBad` during SETTLE. The row is now logged but skipped for settle checks
   and settle coverage. Later complete intervals must still meet the unchanged
   120 ms coverage/gap rules; the next 7.07-second endpoint can establish coverage.
2. The first settle reference used serial service time and the latest snapshot,
   without requiring that snapshot's timestamp to be inside SETTLE. A pre-7-second
   snapshot could therefore establish the wrong attitude reference or latch a
   motion failure. Reference and IMU coverage now use in-window snapshot timestamps.
   Serial-service cadence remains a distinct, explicitly named gap check.

There was no direct transfer-phase assignment to `_settleBad`: start reset it,
service motion checks were inside [7,8), and FLOW motion magnitude was never a
settle gate. The leak was through observations that crossed the boundary or were
serviced after the boundary while still representing pre-window data.

`FlowRotationSettle` now initializes a fresh context on entry, ignores pre-window
IMU snapshots, and creates its attitude reference from the first finite, valid,
fresh in-window IMU snapshot. Service observations and FLOW frames remain separate.
First failure is latched once, including observed values and capture-relative and
absolute timestamps. Later observations cannot overwrite its reason or evidence.
At 8 seconds, the existing first/last coverage tests run, without extending capture.
Failure prevents Pitch collection and still dumps the already captured raw rows.

No gyro/accel/attitude/dt/R2 threshold, settling duration, consensus calculation,
bias calibration, controller, mixer or motor behavior was changed.

### Acceleration and timestamp audit

`AccelSensor::begin` sets scale to device g/count times `ACCEL_G=9.80665`.
`AccelSensor::update` converts raw counts to m/s2, applies alignment and the
existing acceleration bias handling. `SensorManager::captureMotionAccel` publishes
that vector with its publication timestamp. `publishMotionImu` retains this timestamp
and adds gyro/attitude; `SerialManager` reads the mailbox and `MotionEstimator::predict`
stores the snapshot. `MotionEstimator::stationary` is const and has no latch or
other side effect: it checks validity, finite vectors, age, gyro norm and accel norm.

No g-versus-m/s2 mismatch was found in this path. The gate uses gravity +/-0.5 m/s2,
not gravity-subtracted linear acceleration. A unit/calibration/hardware fault in a
specific sensor reading is not ruled out by that source audit. The new diagnostic
reports the actual norm used by the gate. Accel snapshot age equals the shared
accel-mailbox publication timestamp age; this is not a hardware conversion timestamp
or a separately observed physical sensor age. Gyro/attitude are added later, so
this is a coherent mailbox publication convention, not simultaneous sensor exposure.

### Exact diagnostic output

After raw/phase rows, one `FLOWROT SETTLE` line reports:

- `settle_passed`, `settle_failure_reason`;
- `settle_failure_elapsed_us`, `settle_failure_timestamp_us`;
- `settle_gyro_norm`, `settle_gyro_limit=0.05` (rad/s);
- `settle_accel_magnitude`, `settle_accel_min=9.30665`,
  `settle_accel_max=10.30665` (m/s2);
- `settle_roll_delta`, `settle_pitch_delta`, `settle_yaw_delta`,
  `settle_attitude_limit=0.035` (radians);
- `settle_imu_age_us`, `settle_imu_gap_us` (the latter is the service gap);
- `settle_flow_dt_us`, `settle_flow_gap_us`, `settle_flow_frame_count`;
- `imu_first_elapsed_us`, `imu_last_elapsed_us`, `flow_first_elapsed_us`,
  `flow_last_elapsed_us`, `crossing_flow_ignored`;
- `values=FIRST_FAILURE|LATEST`, `settle_accel_snapshot_age_us`,
  `accel_timestamp_source=ACCEL_MAILBOX_PUBLICATION`.

The four coverage endpoints are final capture diagnostics; the measured-value
block is frozen at the first failure. On PASS it contains latest observations.
NaN means a numeric observation was unavailable; an unset coverage timestamp is
zero, not proof of a sample at capture start. Failure timestamps are zero on PASS.

Subreasons distinguish `imu_invalid`, `imu_stale`, `gyro_not_stationary`,
`accel_not_stationary`, `attitude_changed`, `imu_first_coverage_missing`,
`imu_last_coverage_missing`, `imu_service_gap`, `flow_timing_invalid`,
`flow_first_coverage_missing`, `flow_last_coverage_missing`, `flow_gap`,
`insufficient_flow_frames`, `bias_invalid`, `context_changed`, and `none`.
Global context failure before 7 seconds aborts the capture without fabricating a
settle failure; the capture's overall context reason remains available.

There is no repeated output during sampling. Threshold violations keep their
first reason even if the final coverage is also insufficient. A stationary
synthetic case matching the supplied small rates, attitude and 37-44 ms FLOW
cadence passes; an unseen accel violation reports its measured magnitude explicitly.

### Incomplete capture reporting

A segmented failure before a valid Pitch acquisition now emits:

```
FLOWROT FIT status=INCOMPLETE ... quality=pitch_settle_failed candidate_eligible=0
```

No partial coefficients, condition or R2 are calculated or printed for this case.
Raw Roll rows and phase diagnostics are retained; history can store only the
explicitly invalid summary. A failed hold-out likewise reports INCOMPLETE and
cannot enable recommendation. The offline analyzer recognizes this status,
returns no coefficient array and omits the optional whole-fit comparison for
such an incomplete capture.

### Retest without changing thresholds

With propellers removed and ARM off, after valid independently checked bias:

```
build_info
flow_rot_capture 14 SEGMENTED
```

First leave the aircraft stationary for all 14 seconds. Require
`settle_passed=1`, `settle_failure_reason=none` and nonzero Pitch-phase rows.
The rotation fit should still reject insufficient excitation: that is expected
for a stationary test and is separate from settle validity. Save the ENTIRE dump,
especially `FLOWROT SETTLE`. Then repeat with the documented Roll / transfer /
stationary settle / Pitch schedule. If it fails, send the first-failure line;
do not change thresholds based only on the final generic rejection.

Changed files: new `FlowRotationSettle.h`; `FlowRotationCapture.h`, `Cli.h`,
`FlowRotationConsensus.h` (incomplete-report handling only), offline analyzer and
its tests, segmented test fixtures, new `settle_diagnostics_tests.h` and runner.
No source change to MotionEstimator, acceleration processing or control settings.

| Final settle-audit verification (2026-10-14) | Result |
|---|---|
| Complete native suite | **390/390 PASS** |
| Final rotation/settle suite, including full stationary capture | **46/46 PASS** |
| Rotation offline analyzer | **12/12 PASS**, including INCOMPLETE parsing |
| Existing axis offline analyzer | **6/6 PASS** |
| ESP32-S3 build | **SUCCESS** |
| Static RAM | **241496 / 327680 bytes**, +176 versus segmented build |
| Flash | **1093201 / 6553600 bytes**, +2420 versus segmented build |
| Actual Cli::execute frame | **912 / 1536 bytes** |
| git diff --check | PASS; existing line-ending warnings |
| Upload / settings changes / motor activation | None |

Three additional native groups cover stationary settle with the supplied attitude
and small-rate pattern, 37-44 ms FLOW cadence, violent transfer isolation, pre-window
IMU snapshots, invalid boundary-crossing FLOW, gyro/accel/attitude/stale/invalid-IMU
failures, exact service and FLOW gaps, missing start/end coverage, frozen first
failure measurements, and incomplete output without coefficients/R2. Capture-level
fixtures also verify a completely stationary 14-second run reaches Pitch collection,
while correctly failing the later excitation test. Existing bias/context, ARM,
segmented hold-out, normal capture and control regressions remain passing.

Logs: `.pio/settle-tests.log`, `.pio/settle-focused.log`, `.pio/settle-build.log`.
The build retains existing vendored/framework warnings. No on-aircraft success
or explanation of the historical hidden failure branch is claimed. The new
first-failure diagnostic is necessary to identify that branch on a repeated run.
