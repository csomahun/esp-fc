# Configurable FLOW yaw rotation compensation (2026-10-17)

## Scope and source audit

This supersedes the diagnostic-only architecture in FLOW-YAW-INTERACTION.md.
The user reports repeatable propeller-off yaw contamination, with provisional
FLOW-Y coefficient about -1700 counts/rad. The captures were not supplied in this
turn and that fit was not independently verified here. This patch exposes the
requested configurable mechanism; it does not claim hardware compensation success.
The factory/migrated defaults are BOTH ZERO. No -1700 default or save action exists.

Actual runtime source functions:

* Device/FlowUart.h Parser::update/feed decodes aggregate signed X/Y protocol
  counts. SerialManager::serviceFlow invokes MotionEstimator::onFlow.
* MotionEstimator.h onFlow subtracts calibrated bias. configureVelocity snapshots
  settings/revision/mapping and now the separate FlowYawSettings.
* Sensor/GyroSensor.cpp GyroSensor::read captures read completion micros, aligns
  the gyro, applies the existing per-read gyroFilter3/SMA and coherent bias, then
  supplies roll/pitch/yaw to the existing FlowGyroQueue::directSample. No new
  sensor read/filter or fusion dependency was added.
* MotionEstimator::consumeGyro supplies all three rates/timestamps to the existing
  FlowGyroWindow::add. integrate partitions the same causal ZOH FLOW interval for
  all three axes. updateControlVelocity uses its exact intervalStartUs..timestampUs.
  This is the existing reliable observed boundary, which can differ from the
  last accepted VELOCITY_PI sample after a timing-retention/re-anchor episode.
* updateControlVelocity computes rotation counts and translation residuals before
  the existing attitude/yaw rejection. Downstream invert/swap, scale*height/dt,
  outlier rejection and PT1/priming remain unchanged.
* Control/FlowAttitudeValidity.h flowAttitudeLimits still rejects
  fabs(accepted IMU gyro.z)>0.5f rad/s (about 28.65 deg/s). It is hardcoded and
  was not parameterized. updateControlVelocity and tick keep their existing
  attitude_or_yaw/YAW_RATE_LIMIT behavior. Compensated high-yaw capture rows can
  therefore look good while velocity/control remain intentionally invalid.
* Cli.h get/set parameter table and FlowHoldConfig::set expose the new values;
  Model::preSave/postLoad and Storage.h ConfigStorage handle normal persistence.

All C++ paths above are under lib/Espfc/src. The production gyro yaw is the same
earlier per-read filtered/aligned/bias-corrected signal as roll/pitch, not the
later control-loop filtered snapshot used by the guard. No instantaneous yaw*dt,
Euler heading subtraction, or separately scheduled yaw integration is used.

## Architecture, equations and defaults

The temporary diagnostic queue/history was removed from Model. Capture now reads
MotionEstimator's shared production integral. Control/FlowYawDiagnostics.h is
only a capture-payload definition. The former side-channel reference fixture is
native-test-only. There is one production gyro transport and one interval
integrator; diagnostics cannot publish control data or alter the estimator.

For sensor-axis corrected counts (raw minus bias):

```
rotX_RP = kXRoll * deltaRoll + kXPitch * deltaPitch
rotY_RP = kYRoll * deltaRoll + kYPitch * deltaPitch
rotX_Yaw = kXYaw * deltaYaw
rotY_Yaw = kYYaw * deltaYaw
rotX_total = rotX_RP + rotX_Yaw
rotY_total = rotY_RP + rotY_Yaw
translationX = correctedX - rotX_total
translationY = correctedY - rotY_total
```

Yaw terms are added only for nonzero coefficients, preserving the original
Roll/Pitch expression when both are zero (including avoiding unnecessary +0
arithmetic). Configurable coefficients are counts/rad, finite [-10000,+10000]:
flow_rot_x_yaw and flow_rot_y_yaw, each default 0. Roll/Pitch coefficients and
matrix readiness retain their previous meanings. Existing compensation enable
controls the full matrix; yaw coefficients do not enable compensation on their own.

Measured convention provided by the user: left yaw has positive gyro Z/deltaYaw.
At kYYaw=-1700, +0.03 rad predicts -51 counts; -0.03 rad predicts +51 counts.
CorrectedY=-51 and predictedY=-51 gives residual approximately zero. The sign is
subtraction of predicted sensor motion, before axis inversion/swap. No scale,
mapping, K roll/pitch, gain, height, ToF, activation-delay, PID, mixer, motor or
static yaw trim setting was changed. New coefficients are never automatically fit.

## Validity and continuity

The SPSC queue retains 32 slots/release-acquire ownership/drop epochs. Each slot
now carries yaw (20 rather than 16 bytes). Roll/pitch usable validity remains
independent of yaw finite validity. Invalid roll/pitch/read/calibration markers
still reset all history; nonfinite/missing yaw marks only yaw integral unavailable.
Standalone legacy add/push callers that supply only roll/pitch have unavailable
yaw, rather than invented zero observations. Legacy predict-fed history supplies
sample.gyro.z explicitly; actual ESP32 operation uses the direct producer.

History retains 192 points (16 rather than 12 bytes each). Causal partition math,
10 ms internal gap, 5 ms terminal tail, 120 ms maximum window, timestamp ordering,
queue overflow recovery and micros wrap handling remain unchanged. Result::valid
still means existing roll/pitch coverage; Result::yawValid independently requires
finite yaw for EVERY contributing ZOH segment. A partial yaw sum is never used as
an accepted delta. Metadata-only covers calls do not claim yaw integration valid.

With compensation enabled and either yaw coefficient nonzero, rotationValid
requires existing matrix/timing/IMU/coverage prerequisites PLUS valid yaw coverage
and finite coefficients. Missing yaw rejects rotation validity and control follows
its existing rotation_unconfigured_or_timing safe path. Existing timing-retention
coverage checks also require yaw when configured; retention cannot bypass missing
yaw coverage. Coefficient revision changes keep existing reprime/reset behavior.
With both yaw coefficients zero, missing yaw does not add any new rejection to
the Roll/Pitch path. With compensation OFF, yaw availability is not a new gate.
All unrelated freshness and safety gates remain intact, including the yaw guard.

## Persistence and CLI

FlowVelocitySettings is the existing persisted v3 block: its size/layout was NOT
changed. New FlowYawSettings is appended AFTER the previous v14 configuration tail
(yawStaticTrim). Storage writes version 15. V1..V14 migrations preserve their
entire known prefix and initialize only the new yaw fields to zero. Unknown
versions/sizes are rejected as before. Corrupted/nonfinite yaw settings reset to
zero and disable FLOW hold on load; other configuration is preserved. No stored
record is reinterpreted with shifted old fields. A later normal save commits v15;
this task did not save hardware settings. Older firmware does not understand v15,
so preserve a complete dump before any later saved configuration/firmware rollback.

```
get flow_rot_x_yaw
get flow_rot_y_yaw
set flow_rot_x_yaw 0
set flow_rot_y_yaw -1700
```

The last two commands are a USER bench experiment only, not firmware defaults.
Do not save initially. Normal save/reboot persistence is supported and tested but
not invoked by this task. A reboot without save reloads the previously stored
values; explicitly restoring both to zero also removes the experimental term.

## Diagnostics without semantic changes

flow_rot_capture retains all previous columns in order. In particular,
diag_translational_x/y continue to subtract ONLY Roll/Pitch, so baseline-versus-new
comparison must use the NEW translation_x/y for the yaw-compensated result.
The previous delta_yaw_rad, gyro_yaw_rad_s and yaw_integration_valid now come from
the shared production integral over that exact same interval.

Appended fields:

* rotational_x_roll_pitch / rotational_y_roll_pitch
* rotational_x_yaw / rotational_y_yaw
* rotational_x_total / rotational_y_total
* translation_x / translation_y
* yaw_compensation_valid
* flow_rot_x_yaw / flow_rot_y_yaw

The old diag_rotation_valid retains its Roll/Pitch meaning. Use the new
 yaw_compensation_valid together with existing FLOW/gyro/calibration/yaw flags;
printed zero deltas/contributions on unavailable yaw are NOT valid compensation.
A high-yaw guard rejection does not prevent these read-only count diagnostics.
The main velocity status additionally prints deltaYaw, yaw timing validity and
RP/yaw/total rotation contributions. Existing production rotX/rotY (and existing
rotation total diagnostic fields) represent the TOTAL configured compensation.
No Blackbox field was added/reordered; existing rotation channels remain totals.

The host analyzer now includes translation_x/y in baseline statistics and signed
fits when new valid compensated fields are present. Legacy capture files remain
supported. Invalid compensated rows are excluded. Run each capture separately:

```
python tools/analyze_flow_yaw.py before.txt --output before.json
python tools/analyze_flow_yaw.py after.txt --output after.json
```

Compare baseline noise, positive/negative yaw residuals, correlation and slope,
with equivalent height/texture/pivot/rates. Existing diag_translational_y remains
a within-capture RP-only comparison; new translation_y is the candidate total.
No analyzer applies coefficients, changes the guard or tunes the aircraft.

## Files changed

Under lib/Espfc/src: Control/FlowYawSettings.h (new), Control/FlowVelocity.h,
Control/FlowHold.h, Control/FlowGyroQueue.h, Control/FlowGyroWindow.h,
Control/FlowYawDiagnostics.h, Sensor/GyroSensor.cpp, MotionEstimator.h,
SerialManager.cpp, Cli.h, Model.h, ModelConfig.h, Storage.h,
FlowRotationCapture.h and Blackbox/FlowVelocityPiDebug.h (text status only).

Tests: test/test_flow_velocity/yaw_compensation_tests.h (new),
yaw_diagnostics_tests.h, test_flow_velocity.cpp and time_association_tests.h;
test/test_flow_hold/test_flow_hold.cpp and hover_tests.h;
test/test_rc_deadband/test_rc_deadband.cpp and the version assertion in
test/test_height_estimator/test_height_estimator.cpp. Host analyzer and its existing unit
tests were extended. FLOW-YAW-INTERACTION.md links this successor report.
Existing unrelated worktree changes were preserved.

## Tests, memory and verification

New yaw_compensation_tests.h exercises signed +/-0.03 rad and -1700 -> -/+51
counts, near-zero residual, combined R/P/Y, numerical equality with zero yaw and
missing yaw, nonzero yaw coverage failure, shared-window wrap/invalid yaw, v15
round trip/range/NaN/Inf/defaults, exact v14-prefix migration, corrupt yaw config,
appended capture fields/nonmutation and unchanged high-yaw guard. Existing direct
gyro gap/tail/overflow, timing retention, IMU/ToF, DIRECT, PI, calibration and
storage regressions remain included. Historic storage-version assertions and
FlowTimeTrace RAM accounting were updated for the append-only version/new result.
Native tests prove math and wiring, not the provisional physical coefficient.

Production fixed arrays now use 32*20=640 FIFO bytes + 192*16=3072 history bytes
=3712 fixed lifetime heap bytes (previous production arrays 2816). Removing the
diagnostic-only 2816-byte arrays gives a net 1920-byte reduction relative to the
previous yaw-diagnostic build's combined arrays, before allocator metadata.
No per-sample allocation or blocking was introduced. The full translation-capture rows retain the legacy FlowVelocitySample prefix,
without the newly appended yaw-only fields; normal/segmented rotation rows use
the existing compact format plus capture yaw payload. This prevents enlarging
the static capture array merely because runtime control snapshots gained yaw
fields. An initial build exposed that static DRAM limit; no capacity was changed.
Final static RAM and stack checks are below.

Commands:

```
pio test -c test/all_native.ini -e native
python tools/test_analyze_flow_yaw.py
pio run -e esp32s3
git diff --check
```

ESP32-S3 release build: **SUCCESS**. Static RAM **257904 / 327680 bytes**;
flash **1140257 / 6553600 bytes**. Relative to the preceding yaw-diagnostic build,
static data is +408 bytes and fixed gyro heap arrays are -1920 bytes (allocator
metadata excluded). No additional allocation sites remain; the diagnostic-only
two arrays were removed and the existing production two arrays expanded.

Xtensa stack frames: Cli::execute **912 / 1536-byte budget** (unchanged),
GyroSensor::read **80 bytes** (unchanged), MotionEstimator::consumeGyro **144 bytes**,
Cli::onFlowDiagnosticFrame **128 bytes** (previous 160),
FlowRotationCapture::row **672 bytes** (previous 656). Individual frame sizes do
not establish full nested task-stack or hardware high-water usage.

Analyzer tests: **4/4 PASS**, including legacy/new residual fields and invalid
compensated-row rejection. Final full native suite: **484/484 PASS, 15 groups**.
`git diff --check`: **PASS**. Logs: .pio/yaw-comp-native.log, .pio/yaw-comp-build.log.
No hardware flash, settings save, arm, motor run or physical success claim.

## NEXT HARDWARE TEST

1. Remove propellers. Keep disarmed and ARM OFF. Fix the aircraft's yaw pivot,
   level at 0.5-0.8 m above textured ground. Record sensor offset/height and log
   all terminal output. Preserve the existing complete configuration dump.
2. Wait stationary for gyro/FLOW calibration. Run:

   ```text
   build_info
   get flow_rot_x_yaw
   get flow_rot_y_yaw
   get flow_rot_comp_enable
   flow_calibration_status
   flow_velocity_status
   ```

   Confirm BOTH yaw coefficients are initially zero, compensation is enabled
   with the existing Roll/Pitch matrix, and calibration is valid.
3. Baseline:

   ```text
   flow_rot_capture 10
   ```

   0-2 s stationary, 2-4 s LEFT yaw, 4-5 s stationary, 5-7 s RIGHT yaw,
   7-10 s slower yaw. Minimize translation/tilt. Wait for the full dump and save
   it as before.txt. Record flow_rot_capture_status.
4. Temporary experiment, DO NOT SAVE:

   ```text
   set flow_rot_x_yaw 0
   set flow_rot_y_yaw -1700
   get flow_rot_x_yaw
   get flow_rot_y_yaw
   flow_rot_capture 10
   ```

   Repeat exactly the baseline motion/height/texture; save full output after.txt.
5. Run after the dump:

   ```text
   flow_rot_capture_status
   flow_gyro_coverage_status
   flow_velocity_status
   ```

6. Analyze both files using the two host commands above. Compare translation_y
   against stationary noise and directional reversal, and confirm translation_x
   did not worsen. Check all timing/coverage flags and capture drops first.
7. Send complete before/after text and JSON plus geometry/motion notes. Report
   over/undercompensation residuals; do not automatically tune or raise the guard.
8. Restore the unsaved experiment:

   ```text
   set flow_rot_x_yaw 0
   set flow_rot_y_yaw 0
   ```

   Do not arm motors or save the experimental coefficient.
