# FLOW axis audit and calibration tools

Scope: branch `pwm_change`, ESP32-S3. This is a measurement/calibration change,
not evidence that the aircraft's Y/Pitch fault is fixed. No firmware uploaded,
no motors activated, no gains/signs/mapping/endpoints installed automatically.
The captured-throttle AltHold implementation is retained. EEPROM stays schema12;
no new persistent setting or synthetic calibration is added.

## Bias acceptance update

The hardware-discovered startup bias defect and its fix are documented in
[FLOW-BIAS-VALIDATION.md](FLOW-BIAS-VALIDATION.md). Calibration now requires
100 contiguous quiet samples plus 50 independent validation samples; sigma must
not exceed 10 counts/frame. Use `flow_bias_validate 5`, then after the duration
`flow_bias_validate` to inspect the independent read-only check. It reports
explicit failure reasons and elapsed/remaining time; isolated skipped diagnostic
rows do not automatically fail a statistically valid window. Calibration itself
still requires contiguous samples, now within a 12-second attempt deadline.

## Findings and actual two-axis path

There is no demonstrated accidental X/Y sign or PI asymmetry in the current
source. Both UART coordinates are decoded from the SAME 14-byte packet before
publication. A physically correct bench sign does not prove calibrated sensitivity,
rotation subtraction, acceptable latency, or loaded thrust response.

| Stage | X / lateral / Roll | Y / longitudinal / Pitch |
|---|---|---|
| Parser | signed LE bytes2..3 | signed LE bytes4..5 |
| Timestamp | shared host decode timestamp | same timestamp/sequence |
| Bias | rawX-biasX | rawY-biasY |
| DIRECT mapping | optional invertX, then swap | optional invertY, then swap |
| DIRECT deadband | subtract configured magnitude `flow_hold_deadband_x` | independent `flow_hold_deadband_y` |
| DIRECT filter | PT1 `flow_hold_lpf_hz_x`, actual frame dt | same PT1, independent `flow_hold_lpf_hz_y` |
| DIRECT output | source-axis signed Kp; route to Roll | source-axis signed Kp; route to Pitch |
| VELOCITY rotation | correctedX-kXR*dRoll-kXP*dPitch | correctedY-kYR*dRoll-kYP*dPitch |
| VELOCITY scale | raw-sensor X radians/count | independent raw-sensor Y radians/count |
| VELOCITY mapping | invert sensor axes, scale, then swap | same order; no DIRECT deadband/filter |
| Height/dt | negative mapped radians * height / frame dt | same |
| Velocity filter | PT1, `flow_vel_lpf_hz` | same cutoff, independent state |
| Velocity target | 0 m/s right | 0 m/s forward |
| PI | error=-right velocity, `flow_vel_kp_x/ki_x` | error=-forward velocity, `flow_vel_kp_y/ki_y` |
| Limits | independent I and maxRoll in degrees | independent I and maxPitch in degrees |
| Pilot | Roll stick outside deadband resets Roll PI | Pitch stick outside deadband resets Pitch PI |
| Injection | add actual offset to desiredAngle.x in ANGLE | add offset to desiredAngle.y in ANGLE |
| Downstream | unchanged outer angle PID, inner rate PID, mixer/PWM | unchanged corresponding paths |

The rotation matrix is in RAW sensor coordinates before inversion/swap. A full
non-diagonal matrix already existed; this change adds fitting and quality checks.
There is deliberately no new diagonal approximation, extra low-pass stage or
arbitrary Y gain. DIRECT does not acquire velocity scaling/rotation compensation.
DIRECT filters reset on invalid gates/configuration/bias changes and prime from
new frames. Velocity filters reset on rejection/configuration/source change and
prime before becoming valid. Both architectures have identical per-axis code;
independent saved parameters and swap routing can produce intentional differences.

Exact velocity math (`c`=bias-corrected counts/frame):

```
rX = kXR*dRoll + kXP*dPitch
rY = kYR*dRoll + kYP*dPitch
tX = cX-rX; tY = cY-rY
sx = (invertX ? -tX : tX)*scaleX
sy = (invertY ? -tY : tY)*scaleY
right_raw   = -(swapXY ? sy : sx)*height/frame_dt
forward_raw = -(swapXY ? sx : sy)*height/frame_dt
```

Counts/frame -> radians/frame -> m/s is dimensionally consistent. The UART
protocol itself does NOT establish counts/radian or a trusted optical quality
field. For swap0/invertX0/invertY1, negative rawX is rightward and positive rawY
is forward, provided the installation agrees. Positive rightward velocity requests
negative Roll; positive forward velocity requests negative Pitch. The math is not
a substitute for the four labelled motion checks.

Relevant code: `Device/FlowUart.h`, `SerialManager::update`,
`MotionEstimator::predict/onFlow/updateControlVelocity`, `Control/FlowHold.h`,
`FlowVelocityPi::update`, `Controller::outerLoop/innerLoop`, `Output/Mixer.cpp`.
The mixer/rate PID/PWM files were not edited for this task (the worktree already
contained earlier edits to some of these files).

## Concrete corrections and synchronization

1. The old gyro integral accumulated between service calls and accepted up to5 ms
   duration discrepancy; equal durations did not prove equal endpoints. New
   `FlowGyroWindow` retains192 timestamped gyro points (2304 bytes) and integrates
   exactly `[previous FLOW endpoint,current FLOW endpoint]`. It uses causal
   piecewise-constant gyro values. Portions outside the interval are excluded;
   a later gyro VALUE cannot change an earlier integral. Duplicate IMU sequences
   remain ignored. Gaps >10 ms, missing starting coverage, intervals >120 ms, or
   terminal last-value extrapolation >5 ms reject coverage. Time subtraction uses
   signed modular comparisons within the short bounded history; wrap is tested.
   Coverage includes an explicitly reported last-value tail, not invented samples.
   No claim is made that host endpoints equal the optical exposure endpoints.
2. Slow UART fragment assembly could previously look like an isolated timely
   packet. Assembly >5 ms now marks timing unreliable for estimator/calibration;
   the parser still publishes the same whole X/Y packet for DIRECT. Existing
   backlog detection rejects buffered batches without inventing their timestamps.
3. `FlowVelocityPi` now starts an allowed axis at zero P/I/correction and consumes
   that activation sequence. Only a subsequent valid sequence generates output.
   Override/re-entry and invalid data reset the independent axis. This intentionally
   changes VELOCITY_PI activation; DIRECT behavior is retained.
4. The old CLI preview reported a stateless P-only approximation. The new command
   reports independent, persistent bench PI instances executing the same PI class
   on real estimator samples. They reset on arm/invalid/stick override/configuration
   change and are never returned for attitude injection. The legacy telemetry
   `previewRoll/previewPitch` P-only fields are retained for compatibility; the new
   command explicitly reports the isolated PI instances, not those legacy fields.
5. Translation calibration previously required nonzero calibrated velocity scales
   and integrated filtered velocity. It now derives scales directly from
   height-weighted compensated counts, so scale0 can be calibrated without inventing
   a starter value. Historical velocity displacement remains a diagnostic summary.

The interval begins at the previous decoded FLOW endpoint, including rejected
frames; it is not stretched across rejected frames. After unreliable timing the
next interval is re-primed. This avoids associating a new frame's counts with two
frames of gyro. Full physical synchronization still requires knowing the module's
exposure/transport latency, which is not present in this UART protocol.

Height is the latest valid selected height at FLOW processing time. The sample
records FLOW timestamp, height timestamp and age at that FLOW timestamp. Existing
velocity height-age maximum250 ms remains; ToF selection has its stricter150 ms
freshness bound. Future-dated height fails unsigned age validation. Policy changes
or actual source changes reset velocity priming; `height_source_changes` counts
initial selection and invalid transitions too. No interpolation/history is added:
there is not yet measured evidence it improves this sensor. AUTO's explicit
positive override priority and ToF source policy remain as documented in
[VL53L0X-HOVER.md](VL53L0X-HOVER.md).

## Commands, coherent trace and units

New disarmed commands:

```
flow_axis_trace
flow_quality_capture 5
flow_quality_status
flow_axis_calibrate
flow_axis_calibrate RIGHT 0.5
flow_axis_calibrate reset
flow_position_reset
```

Improved existing commands:

```
flow_velocity_preview
flow_rot_capture 5
flow_rot_capture_status
flow_translation_capture 5
flow_translation_analyze X 0.5
flow_hold_status
```

`flow_axis_trace` reads the existing coherent controller mailbox snapshot. It
contains the estimator frame and the control decision at that completed controller
iteration. Frame/controller timestamps and age are distinct. No filter/integrator
runs in response to the command. Fields include raw/bias/corrected/mapped counts,
rotation/translation counts, integrated gyro radians, frame dt, height/source/age,
scales, velocity/target/error m/s, P/I degrees, requested/applied angles/limits,
per-axis control reasons, common estimator validity/reason, matrix and saturation.
`filtered_x/y` explicitly identify their units: DIRECT sensor-axis counts/frame;
PI body-axis filtered m/s. No pre-rotation counts filter exists in the PI path.
The two `x_valid/y_valid` flags currently both represent shared estimator validity;
Roll/Pitch control activity/reasons and stick overrides are independent.

The estimator still fails both axes together on scale/height/gyro/rotation/outlier
faults. Independent estimator acceptance was conditional in the task; it is not
introduced here because the shared priming/sample-valid contract is used throughout
controller/cache/logging. Claiming one-axis validity without changing that entire
contract would be unsafe. This is explicit, not disguised as independent validity.

`confidence_x/y` are0/1 estimator-eligibility indicators ONLY, labelled accordingly.
They are not a manufacturer's optical confidence and never suppress control data.
Per-axis MAD outliers in quality windows are diagnostic; existing physical
`flow_vel_max_mps` outlier rejection remains the only velocity magnitude gate.
Boot counters report each mapped-axis speed outlier separately, but a rejected
axis still invalidates the shared sample. No new heuristic rejection is enabled.

## Quality capture and sensor health

Quality acquisition stores at most256 complete rows, raw/corrected X/Y and
rotation-valid translation X/Y. Normal mode is a rolling window; `capture 1..10`
resets the diagnostic window, records silently, then freezes. Query
`flow_quality_status` after the duration. It does not wait in the controller loop.
Arming terminates a requested bench capture. Once frozen, start another capture
for a new window. Only available finite translation samples enter its statistics.

On-demand statistics: mean, population standard deviation, median, MAD, min/max,
RMS, successive accepted-sample delta RMS, zero crossings, and count exceeding
max(1 count,6*1.4826*MAD). Translation delta statistics can bridge invalid rows;
consult its accepted sample count. Motor-running motion is not automatically
sensor noise: compare stationary and labelled motion tests separately.

Timing statistics use reliable positive FLOW frame intervals, not a forced40 ms.
Late means >60 ms, a diagnostic label only. Host duplicate timestamps and actual
buffered-batch/slow-assembly counts are available. True duplicate/dropped SENSOR
frames are `UNKNOWN`: packet repetition is legal at rest and no known sensor
sequence counter exists. Parser invalid/timeout counters are lifetime counters.
`BOOT_HEALTH` additionally reports estimator accepted/rejected/stale and overlapping
height/gyro/timing/rotation/scale/outlier conditions since boot. Capture counters
reset when capture starts; they are not interchangeable with boot counters.

Bias/stddev refer to startup/manual zero calibration. Attempts, successes, failures,
last result and retry delay are reported; the stationarity/100-sample/startup/retry
safety rules are not weakened. Airborne diagnostic bias candidate is averaged
`raw-rotation` only with armed, fresh centered-stick telemetry, valid low horizontal
velocity (<0.05 m/s), valid near-stationary ToF vertical velocity (<0.05 m/s), and
low Roll/Pitch/Yaw rates (<0.05 rad/s). Confidence=min(samples/100,1) is sample
support only. Constant real drift and bad scales can mimic bias. Candidate values
are NEVER written to runtime bias or persistent settings.

Relative X/Y is the sum of accepted filtered body velocities * frame dt. It is
NOT a world-fixed position, especially during yaw, and skips invalid intervals.
Use `flow_position_reset` before each move. It never drives control. No experimental
position controller is added because the prerequisite physical estimator validation
has not been supplied. VELOCITY_PI remains zero-velocity damping, not position hold.

## Rotation calibration

`flow_rot_capture 5` collects up to256 actual estimator-frame snapshots, dumps
rows after capture and fits two regressions against BOTH integrated Roll and Pitch.
It fits corrected counts = kRoll*dRoll + kPitch*dPitch without an intercept, because
bias was already removed. Rows include attitude, raw/corrected counts and coverage.

Acceptance: >=25 usable samples; rejected <=25% of accepted; RMS Roll and Pitch
excitation >=0.002 rad/frame; normal-matrix eigenvalue condition <=100; dt CV<=0.3;
each R²>=0.8; finite coefficients within existing +/-100000 counts/radian bounds.
Configuration/bias changes or buffer overflow invalidate a proposal. Each capture needs
a Roll segment AND a separate Pitch segment within that SAME recording, not a
single diagonal wobble. Separate captures are not combined. Output contains
R², RMS residual counts, timing CV, condition and cross-term percentages. A poor
fit is reported as possible translation/noise, not proven translation contamination.
Coherent translation correlated with rotation is fundamentally indistinguishable
without an external motion reference; even a good fit needs a separate test.

Only an accepted fit prints four `set flow_rot_*` suggestions, marked NOT APPLIED.
The full matrix does not uniquely identify a physical mounting yaw without known
optical geometry/signs/scales; mounting angle is explicitly UNIDENTIFIABLE rather
than an invented angle. Large cross terms are a diagnostic clue, not proof of yaw.

## Translation scales and four labelled motions

Use `flow_translation_capture 5`, make ONE known displacement at approximately
constant height, wait for its dump to finish, then label it:

```
flow_axis_calibrate RIGHT 0.5
```

Repeat captures with LEFT/FORWARD/BACKWARD, always positive distance for these
labels. The helper stores up to32 labelled moves; duplicate use of the same capture
is refused. Configuration changes restart the series. Reset explicitly after
changing sensor mounting or bias calibration. It selects the dominant RAW sensor
axis; >35% cross-axis weighted motion is ambiguous and rejected. Four directions
must agree on axis and sign before mapping/scale suggestions are printed.

Formula: `scale = known_distance / abs(sum(translation_counts * height_m))`.
This does NOT require existing velocity scale or LPF output. It needs >=20 usable
samples, at most1 invalid sample, fresh height/gyro/frame timing/bias and finite
counts. If rotation compensation is not valid, each angular increment must be
<0.003 rad on both axes: use careful pure translation only. Height standard
deviation must be <=10% of mean. Scale must be positive and <=0.1 rad/count.
These numerical screens do not establish physical accuracy on their own.

The report lists direction, distance, average height, summed counts, separate
positive/negative and mean scale per sensor axis, population standard deviation,
repeatability CV and directional asymmetry200*abs(pos-neg)/(pos+neg). The CV pools
directions; repeat each direction to judge repeatability independently. One move
per direction is the minimum mapping dataset, not a high-confidence calibration.
No proposal is installed or saved. `flow_translation_analyze X|Y <signed_m>` remains
available, where X/Y name SENSOR axes and the signed distance follows their
configured body-axis direction. Unlike four-label mapping, it assumes current
inversion is correct; it rejects opposite signs and >25% cross motion.

## Blackbox compatibility and offline analysis

FLOW_HOLD70 layout2 and TOF_ALT_HOLD72 are unchanged. New append-only modes:

| Channel | FLOW_ESTIMATOR73 | FLOW_CALIBRATION74 |
|---|---|---|
|0|translation X counts/frame|raw X counts/frame|
|1|translation Y counts/frame|raw Y counts/frame|
|2|right velocity m/s x1000|bias-corrected X counts/frame|
|3|forward velocity m/s x1000|bias-corrected Y counts/frame|
|4|integrated Roll rad x10000|rotation X counts/frame|
|5|integrated Pitch rad x10000|rotation Y counts/frame|
|6|selected height m x1000|translation X counts/frame|
|7|flags below|translation Y counts/frame|

Signed16 saturation, nonfinite ->0, existing encoder conventions. Mode73 flags:
bit0 velocity valid,1 rotation valid,2 height valid,3 timing valid,4 gyro coverage
valid,5 bias calibrated,6 new FLOW frame in this controller iteration, bits7..12
existing FlowHoldDebug reason code (63 unknown). Mode74 has NO validity flags;
use CLI/capture status to establish validity, not numbers alone. Repeated values
are held snapshots; Blackbox decimation may miss a one-iteration new-frame flag.
Do not count logged rows as sensor frames or deduplicate stationary equal values.

```
python tools/analyze_flow_axes.py "flight.csv" --mode 73
python tools/analyze_flow_axes.py "calibration.csv" --mode 74 --plot axes.png
```

Analyzer handles Blackbox metadata/header CSV, reports logged duration/rate/jitter,
available per-axis statistics, validity/rejection/activity/saturation/override,
and correlations with logged gyro first-difference magnitude, throttle, individual
motors, attitude and height when simultaneous fields exist. It never fills absent
fields from another run. Mode70 decodes the existing PI flag; mode74 cannot invent
height/gyro coverage. Gyro first differences are a row-rate-dependent proxy, not
an actual vibration spectrum. Optical translation is not a noise residual unless
the movement is independently known. Correlation is not causation.

Physical sensor rate, height timestamp offset, true coverage boundaries and known
translation distance are not all present in these8 channels; report marks them
UNAVAILABLE and directs to coherent CLI/frame captures. No calibration or
forward/backward asymmetry is inferred from unknown flight motion. Optional plots
require matplotlib; text analysis uses Python standard library only. Calibration
proposals are exported by the firmware capture commands, not guessed from a flight
CSV with missing reference displacement.

## Hardware validation stages

Do not use the standalone `laser_distance.cpp` pin21/22 sketch as this firmware's
wiring definition. Keep the existing shared bus and inspect `get pin`/`tof_status`.
Install the reviewed build yourself. All stages1..5: propellers removed; do not arm.
Keep existing AltHold configuration unchanged and do not change rate PID/motors.

Initial diagnostics / output disabled:

```
build_info
get flow_
get pin
tof_status
flow_calibration_status
set flow_hold_enable 0
flow_quality_capture 5
```

Wait >5 seconds, then `flow_quality_status`, `flow_axis_trace`,
`hover_timing_status`. Save these outputs. Compare ToF-enabled quiet control timing
against the previous build, using two snapshots30 seconds apart; firmware tests
cannot measure actual800 Hz schedulability or I2C load.

1. Stationary: stable textured flat floor, useful measured ToF height, fixed light.
   Boot zero must report valid. Repeat quality captures; compare raw and corrected
   means/std/MAD for X/Y. No movement while assessing noise.
2. Translation: four labelled moves as above; known height and0.5 m distance,
   repeat each direction. Rotation uncalibrated requires nearly zero attitude
   change. Reject wrong direction, mixed axes or large forward/backward asymmetry.
3. Rotation: `flow_rot_capture 5`, within ONE capture, gentle Roll motion followed by independent Pitch motion about the
   sensor with minimal translation, inside20 degrees. Capture must pass quality.
   Manually review printed matrix suggestions. Only after acceptance apply those
   four measured values with `set`, then `set flow_rot_comp_enable 1`. No fabricated
   example coefficients are supplied. Repeat rotation: translation should approach0.
4. Repeat translation calibration after rotation compensation, apply only measured
   scale suggestions with `set flow_scale_x <measured>` / `set flow_scale_y <measured>`.
   Combined translation/rotation must retain correct motion direction. At two
   heights and two speeds, integrated displacement should agree with measured
   travel. A provisional acceptance criterion is within15% distance and <15%
   directional scale asymmetry; repeat at least3 times per direction. This is an
   engineering test criterion, not a claimed sensor specification.
5. `flow_velocity_preview`: bench PI runs even with master FLOW disabled and mode
   DIRECT. Nonzero configured PI gains are required for nonzero predicted output;
   none are supplied automatically. Verify RIGHT -> negative Roll, LEFT -> positive
   Roll, FORWARD -> negative Pitch, BACKWARD -> positive Pitch after activation's
   zero frame. Roll stick override must not clear Pitch PI, and vice versa.
   Invalid height/timing must zero both preview outputs. No motors are commanded.
6. DIRECT baseline: only after the existing aircraft mechanics/basic attitude are
   validated. Preserve saved DIRECT parameters, record FLOW_HOLD70 if a reference
   flight is needed. Do not interpret this as position hold.
7. Estimator flight: keep `flow_hold_enable 0`, use `set debug_mode FLOW_ESTIMATOR`,
   `save`, `reboot`. Verify intended saved settings before flight. Horizontal output
   is disabled while estimator diagnostics run. AltHold needs its own validation.
8. Before PI flight: validated bias/scales/matrix/mapping, clean frame/height/gyro
   coverage, correct preview signs, independent overrides, stable basic ANGLE,
   sound propellers/mounting, repeated distance agreement, and no material timing
   degradation. Explicitly select VELOCITY_PI/ANGLE and manually enable FLOW only
   after these pass. Start with the existing conservative1 degree maximum (or
   lower tested limit), measured/tuned low P, I=0 initially; no universal P value
   can be justified from the supplied observations. Keep AltHold out of this first
   horizontal-control test. Make a short controlled flight with disarm available,
   log FLOW_HOLD; stop on divergent tilt/yaw, invalidity or persistent saturation.
   Resume bench diagnosis rather than increasing gains to hide divergence.
9. Combine with independently validated captured-baseline AltHold. Separate logs
   for70/72/73 are necessary; never imply they are simultaneous observations.

The exact enabling syntax, after measured gains/calibration have been reviewed:

```
set flow_hold_control_mode VELOCITY_PI
set debug_mode FLOW_HOLD
set flow_hold_enable 1
save
reboot
```

No automatic arming, failsafe bypass, calibration save or in-flight bias update
is implemented. The commands above intentionally require explicit user action.

## Root-cause limits and implementation inventory

- Mapping/sign: code symmetrical, physical signs still require labelled moves.
- Scale: zero scales are conclusively unconfigured, but actual aircraft sensitivity
  requires measured displacement. X and Y are not assumed equal.
- Rotation: missing compensation is a known missing capability in the reported
  setup; whether it dominates Y requires pure-rotation residual measurements.
- Timing: service-window association and delayed fragment admission corrected;
  actual exposure latency and board runtime jitter remain measurements.
- Filtering/PI: symmetric architecture; independent settings and saturation can
  differ. Bumpless activation is corrected; that does not prove airborne recovery.
- Optics/vibration: cannot be distinguished from the observations alone. Compare
  stationary/translated/motor-running datasets; a correlation is only evidence
  for follow-up, not a motor fault diagnosis.

Added: `Control/FlowGyroWindow.h`, `Blackbox/FlowAxisTrace.h`, `FlowQuality.h`,
`FlowTranslationCalibration.h`, `tools/analyze_flow_axes.py`, its Python tests,
`test_flow_velocity/axis_diagnostics_tests.h`, this document.
Modified: `Control/FlowVelocity.h`, `Control/FlowHold.h`, `MotionEstimator.h`,
`Device/FlowUart.h`, `FlowRotationCapture.h`, `Cli.h`, `Model.h`, `ModelConfig.h`,
`Blackbox/Blackbox.cpp`, vendored Betaflight `platform.h`; velocity/UART/height tests.
No persistent configuration additions. All schema12/legacy migrations remain in
the regression suite; DIRECT saved configuration survives unchanged.

Runtime additions: a bounded gyro-history insertion per existing IMU observation,
frame-only history integration and diagnostic collection, small separate preview
PI updates. No new sensor task or I2C operation. Sorting and regression run only
on disarmed CLI capture completion/status, with persistent work buffers. Actual
CPU impact is not proven by native tests; hardware comparison is required.

## Final verification — 2026-10-14

| Check | Result |
|---|---|
| Complete native suite | 371/371 passed; 7 additional groups over the 364-test baseline |
| Offline analyzer | 6/6 Python tests passed |
| ESP32-S3 release build | SUCCESS |
| Static RAM | 239224 / 327680 bytes (73.0%) |
| Flash | 1068665 / 6553600 bytes (16.3%) |
| Actual Xtensa `Cli::execute` frame | 912 bytes; 1536-byte regression budget passes |
| `git diff --check` | Passed; existing LF/CRLF warnings only |
| Hardware upload / motor activation | None |

Commands: `pio test -c test/all_native.ini -e native`,
`pio run -e esp32s3`, `python tools/test_analyze_flow_axes.py`, and
`tools/check_cli_stack.py` against the final ESP32-S3 ELF using Xtensa objdump.
Build/test logs: `.pio/flow-axes-tests.log`, `.pio/flow-axes-build.log`.
The stack figure measures the dispatcher frame, not total task stack depth.
Native tests and compilation do not validate optical accuracy, physical axis
mounting, I2C/CPU timing under flight load, or closed-loop flight stability.

## Rotation consensus follow-up

See [FLOW-ROTATION-CONSENSUS.md](FLOW-ROTATION-CONSENSUS.md) for the current
bounded multi-capture history and independent hold-out workflow. Each capture
still requires both Roll and Pitch excitation. Single-fit automatic setting
suggestions are superseded by explicit `flow_rot_consensus recommend` after
individual quality, repeatability and new hold-out validation pass. Bias
acceptance is unchanged. No coefficients are automatically applied or saved.
