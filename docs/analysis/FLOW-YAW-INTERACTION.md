# FLOW yaw interaction: source audit and bench diagnostics (2026-10-17)

Historical diagnostic-only implementation. The subsequent configurable production
yaw terms and shared three-axis history are described in FLOW-YAW-COMPENSATION.md.
The equations, side-channel memory and source map below describe that earlier build.

## Outcome and limits

No yaw compensation is applied and the yaw guard remains unchanged. Source alone
cannot distinguish negligible aggregate yaw response from linear or nonlinear
contamination in this donor sensor. No new physical recording was supplied for
this task. Reported flight yaw rates and active durations are context, not an
independently decoded hardware result here. The next experiment is disarmed,
propellers removed, with no tuning changes or firmware upload by this task.

The existing rotation capture was missing yaw. It now appends read-only yaw
integration and Roll/Pitch-compensated residual fields, retaining existing field
order/meaning. No new CLI command or Blackbox mode/layout is introduced.

## Production processing: exact source map

Line numbers refer to the source after this patch (functions remain the primary
anchors if subsequent edits shift lines).

| Stage | Actual implementation |
| --- | --- |
| UART decoding | Device/FlowUart.h:110, Parser::feed: 14-byte 0x77/0x0e...0x99 packet; raw X/Y are signed little-endian int16 at offsets 2/4. Counts are sensor protocol counts, not pixels/radians established by code. Repeated fields at 7/9 are separately observed; their mismatch is diagnostic. |
| Parser timing | Device/FlowUart.h:161, Parser::update: isolated receive, unchanged invalid/header error boundary, assembly <=5000 us. Host poll timestamps are not optical exposure timestamps. SerialManager.cpp:252 serviceFlow invokes onFlow at the packet host timestamp. |
| Bias | MotionEstimator.h:500 onFlow; :531 correctedX=rawX-biasX, correctedY=rawY-biasY. Runtime calibrated bias must be valid; raw scale experiments do not establish bias or yaw response. |
| Direct gyro | Sensor/GyroSensor.cpp:62 read; read completion timestamp, alignment/board alignment, existing per-read gyroFilter3/SMA, coherent calibration-ready bias snapshot; existing FlowGyroQueue transports roll/pitch. This is earlier than the full loopSync control gyro notch/RPM/LPF chain. |
| Roll/Pitch history | MotionEstimator.h:413 consumeGyro; Control/FlowGyroWindow.h:45 integrate: causal ZOH partition of the FLOW interval, <=10 ms internal gaps, <=5 ms terminal tail, <=120 ms duration; invalid/loss/order boundaries clear continuity. No yaw field is in the production queue/history. |
| Frame timing | MotionEstimator.h:500 onFlow uses a reliable previous endpoint; updateControlVelocity additionally requires dt 0.005..0.12 s. Retained rejected frames do not create new accepted velocity sequences. |
| Rotation | MotionEstimator.h:626 updateControlVelocity, :651 matrixReady/:654 rotationValid: both matrix rows must be configured, compensation enabled and gyro timing valid. rotX=kXRoll*deltaRoll+kXPitch*deltaPitch; rotY=kYRoll*deltaRoll+kYPitch*deltaPitch. No yaw term. |
| Translation counts | Same function: translationX=correctedX-rotX, translationY=correctedY-rotY. These are sensor-axis count residuals before axis mapping. |
| Mapping and scale | :669: sx=(invertX?-translationX:translationX)*scaleX and similarly sy. lateralRaw=-(swap?sy:sx)*height/dt; longitudinalRaw=-(swap?sx:sy)*height/dt. Therefore scale applies on sensor axes before swap, and the leading minus sign converts image motion to aircraft velocity. Earlier mappedX/Y fields are diagnostics; they are not a second mapping operation. |
| Height/dt | Selected bounded height in meters divided by the same FLOW dt seconds; ToF accepted age <150 ms, other height age <250 ms. These policies were not changed. |
| Outlier | :674: nonfinite or abs(lateralRaw/longitudinalRaw)>configured maxSpeed rejects BEFORE the PT1 filters. A 50x scale produces 50x raw velocity, so outlier rejection from that experiment says nothing about correct scale/yaw contamination. |
| PT1 and priming | :678-681: rejected control estimate resets both velocity filters/priming; accepted samples init PT1 with 1/dt and configured lpfHz, update, and first sample primes rather than becoming valid. Isolated parser-timing retention is a separate existing bounded path (:613). |
| Cached velocity | MotionEstimator::tick :359 checks accepted velocity age <120 ms and current IMU/height/source/attitude eligibility. Source or independent hard failure invalidates cache and resets priming/filters. Timing retention does not bypass the yaw guard. |
| PI/controller | Control/FlowHold.h:275-295 requires velocity.valid, heightValid, revision, timing/gyro/rotation, velocity age and independent gates. Control/FlowVelocity.h:85-96 FlowVelocityPi::update resets on denial, integrates only a new sequence, clamps I/output. Controller.cpp:193 flowHoldOffsets; :118-129 adds degree offsets (converted to rad) to ANGLE desired roll/pitch before outer PID. No yaw offset is added by FLOW. |

All source paths above are under lib/Espfc/src. Actual matrix names are
rotXRoll/rotXPitch/rotYRoll/rotYPitch. The supplied approximate coefficients and
scales were not installed or changed by this task. Capture analysis uses current
settings, not assumed defaults. The implementation estimates body/right-forward
horizontal velocity; it does not rotate it into a yaw-fixed world frame.

## Exact yaw guard

Control/FlowAttitudeValidity.h:25 flowAttitudeLimits checks roll/pitch >0.349066 rad
and **fabs(s.gyro.z)>0.5 rad/s**. Equality at 0.5 is allowed. The yaw threshold is
hardcoded, not a CLI setting. It is about 28.6479 degrees/s.

The input s is the accepted fusion/IMU snapshot: SensorManager.cpp:74 copies
state.gyro into sample.gyro, with the full control-loop filtered aligned gyro.
This is a snapshot rate, not an integrated FLOW-frame angle, quaternion heading
difference, or raw UART quantity. It can differ from the earlier per-read filtered
rate used by the capture's direct diagnostic integral.

flowAttitudeEligibility calls this after finite/quaternion/timestamp/freshness
checks; MotionEstimator::attitudeEligibility supplies the snapshot. It is used
by updateControlVelocity and tick. The control sample's Roll/Pitch integrals and
rotation count subtraction are computed before the rejection branch in
updateControlVelocity (:637-659), but velocity conversion/PT1/PI eligibility are
not allowed past the yaw failure (:664). The detailed reason is YAW_RATE_LIMIT /
yaw_rate_over_0_5rad_s; the public gate is attitude_or_yaw. tick can invalidate
an already accepted velocity between FLOW frames. A finite soft-invalid IMU
publication that itself shows unsafe motion also fails immediately in predict
(:443), rather than entering IMU availability grace.

Ordinary valid high-yaw IMU publications remain finite accepted IMU data; a yaw
guard rejection is not the same as unavailable/stale IMU. Native tests explicitly
show high-yaw production velocity rejected while diagnostic yaw coverage remains
valid. Existing capture prerequisites require fresh IMU/bias/FLOW, not a valid
PI velocity or disarmed PI activation. This permits the proposed yaw experiment
without removing the guard.

## Static yaw trim: motor path only

ModelConfig.h:660 yawStaticTrim (CLI yaw_static_trim, Cli.h:709) is a manually
stored normalized PID/mixer-unit value. Output/YawTrim.h:6 validates finite
abs(trim)<=0.10. YawTrim::request returns pid+trim only when armed and trim is
valid/nonzero; otherwise it preserves the PID value.

Controller.cpp:177 innerLoop computes yaw inner PID output using measured
state.gyro[YAW]. Output/Mixer.cpp:130 updateMixer adds trim AFTER that PID, then
applies yawReverse through sources[MIXER_SOURCE_YAW]. Mixer rules sum stabilized
sources (:151-165); eligible quad configurations then pass those motor requests
through allocateMotors (:175-177), otherwise existing limiting/allocation applies.
Actual motor writing remains in writeOutput. Trim does not feed gyro, accel,
quaternion, Euler attitude, fusion, or optical-flow compensation. It can influence
physical yaw only through resulting motor torque. Nonzero motor counteraction
therefore does not prove zero physical yaw rate; a failed actuator response or
residual rotation still reaches the unchanged guard. yaw_trim_status and the
existing YAW_TRIM Blackbox mode inspect this path without changing it.

There is no aggregate yaw coefficient, yaw lever-arm correction, or sensor-center
geometry model in the FLOW velocity conversion. Generic attitude fusion does use
all gyro axes to estimate orientation; that is not yaw FLOW compensation.

## Diagnostic implementation and field meanings

Control/FlowYawDiagnostics.h reuses the existing FlowGyroQueue and FlowGyroWindow
classes in a separate diagnostic side channel. It does not change either class
or the production roll/pitch records. GyroSensor::read adds one gated diagnostic
record from the same aligned/per-read-filtered, coherent-bias-corrected Z rate and
read-completion timestamp. Calibration/correction failure, nonfinite axis data
or failed reads produce an invalid diagnostic marker while capture is enabled.

Cli::updateFlowCapture services the diagnostic channel on serial visits and
Cli::onFlowDiagnosticFrame integrates exactly the production sample's
intervalStartUs..timestampUs. Capture begins with ordinary coverage priming. FIFO
loss, invalid marker, missing start, internal gap, tail excess or >120 ms window
makes yaw_integration_valid=0. It never synthesizes a gyro sample. Recording is
enabled only during a disarmed rotation capture (normal or segmented); ordinary
flight/idle/translation capture only pays the producer atomic flag/argument finite checks.

FlowRotationCapture::calibrationMode uses compact rotation rows for normal as
well as segmented rotation captures. Existing capture storage size/capacity is
unchanged; translation captures still retain their original full rows and fields.
Existing Roll/Pitch text fields keep order and meaning. New fields are appended:

| Field | Meaning |
| --- | --- |
| gyro_yaw_rad_s | Mean direct gyro yaw over the exact integrated FLOW interval; not the guard's instantaneous sample |
| delta_yaw_rad | Signed causal ZOH yaw integral over that interval; not Euler heading and not cumulative capture angle |
| yaw_integration_valid | Diagnostic coverage valid; inspect together with existing flow/gyro/calibration flags |
| yaw_tail_us | Diagnostic terminal tail; invalid integrals may have incomplete metadata |
| guard_gyro_yaw_rad_s | Current accepted fusion IMU gyro.z used by the guard at observation |
| rotation_comp_enabled | Frozen current capture setting, 0/1 |
| diag_translational_x/y | Read-only corrected counts minus the frozen configured Roll/Pitch K times existing deltas when enabled; corrected counts unchanged when disabled |
| diag_rotation_valid | Roll/Pitch coverage valid and, when enabled, both K rows configured |
| interval_start_us | Exact start endpoint corresponding to these deltas |

The diagnostic residual is explicitly named diag_: it is not a replacement
production velocity, and unavailable coefficients/coverage do not become valid
just because a number can be printed. No cumulative integrated_yaw field is
needed: delta_yaw already partitions each accepted interval. No new field is
used by a control gate. FLOWROT YAW_COVERAGE reports captured rows, dropped rows,
duration and direct-read causal ZOH source. Existing Roll/Pitch FIT output will
normally reject a pure-yaw capture for insufficient Roll/Pitch excitation; that
is EXPECTED and does not disqualify individual usable yaw rows.

Parser-invalid frames may be omitted by the existing accepted-velocity sequence
retention guard instead of producing a new capture row. The analyzer reports
sequence gaps; do not assume absent frames were good. Retained duplicate samples
are not inserted again. Maximum capacity remains 256 normal rows (384 segmented);
10 s at ~25 Hz fits narrowly. If drops occur, use shorter 5 s captures and report
coverage. No parser timing/scheduler/gyro history semantics were changed.

New side-channel storage is fixed lifetime checked allocation: 512-byte FIFO plus
2304-byte history = 2816 heap bytes plus allocator metadata. Failure leaves yaw
coverage invalid. No sampling/capture call allocates/resizes or waits. Compact
capture storage is reused, not enlarged. This adds observational workload only;
physical CPU overhead has not been benchmarked. Capture remains propeller-off.

## Existing diagnostics audited

flow_rot_capture exposes raw/bias-corrected counts, Roll/Pitch deltas/rates,
attitude tilt and timing/calibration. flow_translation_capture additionally
exposes residual/velocity/height but cannot determine yaw without the new data.
flow_translation_analyze evaluates scale/displacement, not yaw contamination.
flow_velocity_status/debug and FLOW_VELOCITY_PI show existing configured/accepted
control state. FLOW_GYRO_COVERAGE_DIAG and flow_gyro_coverage_status inspect history,
IMU and timing coverage; FLOW_ACTIVE_GATE_DIAG / FLOW_ACTIVE_HEIGHT_DIAG and
flow_active_gate_status inspect eligibility/transitions. TOF_HEIGHT_DIAG and
tof_height_diag_status inspect height. These layouts are unchanged and none
provided frame-associated integrated yaw. Full new FLOWROT text rows plus frozen
settings and physical geometry are required for this experiment; a PI-valid-only
Blackbox selection would systematically omit the interesting high-yaw samples.

## Bench design and commands

PROPELLERS REMOVED, disarmed, ARM switch off throughout. Support the aircraft at
0.5-0.8 m over a flat textured surface. Measure lens center height and horizontal
sensor offset from the chosen yaw pivot/aircraft center. Mark the pivot. Keep the
center fixed using a suitable passive fixture, and keep roll/pitch approximately
level. Do not pivot about an arbitrary hand grip: sensor tangential translation
could dominate the result. Do not arm or run motors for this experiment.

Keep the current Roll/Pitch compensation setting ON if that is the working
configuration, and report it. This removes measured small Roll/Pitch contamination
from diag_translational fields while still exposing untouched corrected counts.
Do not switch it off for this task; compare both count series from the same
capture. Reject excessive Roll/Pitch motion rather than expecting K to fix it.

Open CLI, record terminal output to a file, and obtain:

```
build_info
get yaw_static_trim
get flow_rot_comp_enable
get flow_rot_x_roll
get flow_rot_x_pitch
get flow_rot_y_roll
get flow_rot_y_pitch
get flow_scale_x
get flow_scale_y
flow_velocity_status
flow_calibration_status
flow_gyro_coverage_status
tof_height_diag_status
yaw_trim_status
```

Remain stationary until startup gyro/FLOW calibration is complete and valid. If
manual runtime zero is needed, run flow_calibrate_zero while stationary, wait for
completion (100 FLOW samples), then run flow_calibration_status again. Do not
save settings, reset bias during capture, or change gains/scales/mapping/K.

Run flow_rot_capture 10. During that ONE nonsegmented capture:
0-2 s still; 2-4 s positive yaw; 4-5 s still/return with minimal translation;
5-7 s negative yaw; 7-10 s still/repeat slower motion. Do not assume CW sign:
record the direction by hand and compare to gyro_yaw_rad_s. Any return motion is
also real yaw data. Vary rate within each direction so within-direction fits
have predictor variation. Aim for ~30,60,100 deg/s in separate repeated captures,
within the mechanical fixture's safe movement. No guard is changed, so these
rates may intentionally exceed its 28.65 deg/s bound while PI stays disarmed.

Wait silently until the complete dump/summary finishes; avoid extra CLI traffic
while capturing. Then flow_rot_capture_status and the baseline status commands.
Repeat at least three captures per rate/height/texture. Separate 0.5 m and 0.8 m
runs, then a second ground texture. Keep each raw capture in its own file.
Send ALL FLOWROT rows, FIT/GATES/YAW_COVERAGE and capture status, before/after
settings/status, measured lens height/offset/pivot and timing/direction notes.
Do not send only rows with velocity_valid or a fitted coefficient summary.

## Host analysis and objective checks

```
python tools/analyze_flow_yaw.py yaw_capture.txt --output yaw_capture.json
```

Standard library only. tools/test_analyze_flow_yaw.py verifies the analyzer math.
It rejects missing/nonfinite fields, invalid flow/gyro/yaw timing, invalid bias,
invalid diagnostic rotation and dt outside 5..120 ms. Default contamination gates
are |roll/pitch|<=10 deg and |deltaRoll/deltaPitch|<=0.003 rad per interval. These
are OFFLINE quality choices, not changed flight thresholds. Flags/reasons are
counted nonexclusively; parsed/accepted/rejected totals, sequence gaps and accepted
duration are reported. Check FLOWROT YAW_COVERAGE dropped manually as well.

Stationary samples have |mean yaw rate|<=0.05 rad/s. Excited samples have
|mean yaw rate|>=0.2 rad/s. Intermediate samples are reported in accepted totals
but excluded from the baseline/excited groups. Require at least 25 quiet baseline
rows and 25 excited rows PER direction, no unexplained drops/gaps and at least
90% usable rows before interpreting a capture. Poor coverage is inconclusive.
Maintain comparable frame dt; changing dt changes both counts and delta. Analyze
rate bins and separate repeated captures, not a mixture of heights/settings.

For corrected and diagnostic residual X/Y separately:

mean=sum(y)/N; stddev=sqrt(sum((y-mean)^2)/N); RMS=sqrt(sum(y^2)/N).
With x=deltaYaw, y=count: slope=sum((x-xbar)(y-ybar))/sum((x-xbar)^2),
intercept=ybar-slope*xbar; correlation=Sxy/sqrt(Sxx*Syy),
R2=1-sum((y-(slope*x+intercept))^2)/sum((y-ybar)^2).
Slopes are counts/rad; intercepts and noise are counts/frame. Undefined variance
or too few points reports null, not an invented good fit. The JSON includes
combined/positive/negative fits and absolute yaw-rate bins. Physical XY motion
is NOT detectable independently from this aggregate sensor, so fixture geometry
and operator observations are mandatory external quality evidence.

Use these provisional screening criteria (not automatic flight approval):

* Negligible yaw response: excited residual RMS/excursions remain comparable to
  the stationary distribution at each rate/height/texture and no repeatable signed
  trend emerges. Bound the largest observed count residual and convert it using
  current scale*height/dt to compare against an explicit allowed drift budget.
  Low correlation alone is insufficient: nonlinear contamination can have low r.
* Candidate linear contamination: signal >3 stationary standard deviations,
  R2>=0.8, nontrivial excitation/coverage, intercept within about 2 baseline sigma,
  SAME signed CW/CCW slopes within ~20%, and repeat slopes within ~20% across rate
  bins/repeats. With signed delta, positive yaw and negative yaw should give
  opposite signed responses, NOT opposite signed fitted slopes. An opposite-slope
  fit indicates asymmetry/nonlinearity or a sign convention mistake. Repeat over
  heights/textures before interpreting a coefficient.
* Nonlinear/unsafe: inconsistent directional slopes, rate/height/texture dependence,
  hysteresis, large residuals despite low correlation, or contamination/coverage
  too poor to identify the effect. Keep the guard and improve measurement first.

These sample sizes/tolerances are analysis criteria, not proof of a model. Fits
must not mix stationary/calibration failure or roll/pitch contamination into an
apparently strong yaw correlation. Synthetic tests prove diagnostic arithmetic,
not the optical sensor's physical behavior or a safe guard value.

## Candidate next steps, not implemented

A: If yaw is negligible within a measured error budget, the next experiment is
a staged guard study, not compensation. The exact code site is
Control/FlowAttitudeValidity.h:25 flowAttitudeLimits, fabs(s.gyro.z)>0.5f. There is
no current configuration key. A reviewed subsequent patch could parameterize
that one bound with default 0.5, or change the constant for controlled builds;
update the reason string and threshold tests too. Compare 0.5/1.0/1.5/2.0 rad/s
only after bench evidence supports each range. Higher guards allow yaw-induced
false velocity into live PI and can command real tilt/drift. No threshold or
string was changed here, and this task does not authorize that next patch.

B: If a strong repeatable approximately linear aggregate response exists,
empirical kXYaw/kYYaw*deltaYaw terms might be useful for THIS sensor/geometry,
but require hold-out captures and tests before any integration. Do not assume
full-image pinhole behavior from aggregate counts or use fitted slopes from one
texture as universal constants. A body-center lever arm can look linear too.

C: If response is nonlinear/texture-dependent, retain the guard; a constant yaw
coefficient can worsen velocity. Better sensing or a sensor model may be needed.

For lever arm r, pure yaw causes real sensor velocity v_sensor=omega cross r.
In a right-handed horizontal coordinate system v=(-omega_z*r_y,omega_z*r_x).
Magnitude is |omega|*horizontal_offset. Per 1 cm horizontal sensor offset:

| Yaw rate | Tangential sensor speed |
| --- | --- |
| 30 deg/s | 0.005236 m/s (0.524 cm/s) |
| 60 deg/s | 0.010472 m/s (1.047 cm/s) |
| 100 deg/s | 0.017453 m/s (1.745 cm/s) |

Measure signed horizontal lens-center position relative to the aircraft yaw axis,
pivot accuracy, mounting axes and surface height; no dimensions are assumed.
A center-velocity estimate could subtract the known rotational sensor velocity
in body coordinates in a later design. Distinguish this legitimate translation
from image-rotation aggregation before deciding where/how to compensate.

## Modified files and verification

Runtime diagnostic wiring only: lib/Espfc/src/Control/FlowYawDiagnostics.h (new),
Model.h, Sensor/GyroSensor.cpp, Cli.h, FlowRotationCapture.h. Production queue,
window, estimator math, tuning, PID/mixer, yaw trim, height/ToF, scheduler/parser
and Blackbox sources were not changed by this task. Existing worktree edits
including the user's activation-delay limits were preserved.

Tests: test/test_flow_velocity/yaw_diagnostics_tests.h (new) and
 test_flow_velocity.cpp register four native diagnostic tests: zero/positive/
negative yaw and combined R/P/Y; wrap/invalid/gap/tail/overflow; capture text and
nonmutation; and high-yaw data while the production guard still denies velocity.
Host tools: tools/analyze_flow_yaw.py and tools/test_analyze_flow_yaw.py (four
unit tests). This report is the documentation deliverable.

Verification commands:

```
pio test -c test/all_native.ini -e native
python tools/test_analyze_flow_yaw.py
pio run -e esp32s3
git diff --check
```

Final full native suite: **478/478 PASS, 15 groups**. Host analyzer: **4/4 PASS**.
ESP32-S3 release build: **SUCCESS**. Static RAM **257496 / 327680 bytes**;
flash **1138353 / 6553600 bytes**. Additional fixed diagnostic heap storage is
2816 bytes plus allocator metadata; headline static RAM is not total runtime data.
Target Xtensa function frames: Cli::execute **912 / 1536-byte budget**, unchanged;
GyroSensor::read **80 bytes**; Cli::onFlowDiagnosticFrame **160 bytes**;
Cli::updateFlowCapture **32 bytes**; FlowRotationCapture::row **656 bytes**.
Individual frames do not prove total nested task-stack/high-water usage.
`git diff --check`: **PASS**. Logs: .pio/yaw-diagnostics-native.log and
.pio/yaw-diagnostics-build.log. No flash/settings save/motor operation performed.

## NEXT HARDWARE TEST

1. Remove all propellers. Leave disarmed, ARM switch OFF. Fix the yaw pivot,
   level the aircraft 0.5-0.8 m above textured flat ground; measure sensor offset.
2. Record terminal output. Run:

   ```text
   build_info
   get yaw_static_trim
   flow_velocity_status
   flow_calibration_status
   flow_gyro_coverage_status
   tof_height_diag_status
   yaw_trim_status
   ```

3. Hold stationary until gyro/FLOW calibration is valid. If needed:

   ```text
   flow_calibrate_zero
   ```

   Wait stationary for completion, then:

   ```text
   flow_calibration_status
   flow_rot_capture 10
   ```

4. During capture: 0-2 s still, 2-4 s CW yaw, 4-5 s still/return, 5-7 s CCW yaw,
   7-10 s still/slower repeat. Keep center/height fixed and roll/pitch level.
5. Wait for the full dump. Run:

   ```text
   flow_rot_capture_status
   flow_gyro_coverage_status
   tof_height_diag_status
   ```

6. Save the complete terminal text as yaw_capture.txt. Repeat at slower/faster
   rates and the second height/texture in separate files. Analyze:

   ```text
   python tools/analyze_flow_yaw.py yaw_capture.txt --output yaw_capture.json
   ```

7. Send the full text/JSON, settings, measured height/offset/pivot and CW/CCW notes.
