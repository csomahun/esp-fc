# Experimental relative XY position hold (2026-10-18)

## Scope and source audit

An optional outer position P controller now generates velocity targets for the
EXISTING FLOW VELOCITY_PI. Defaults are OFF with zero position gains. It is
relative dead reckoning, not GPS/global position navigation. No real-world hold
performance is claimed. No hardware flash, arm, motor operation, automatic save
or tuning was performed.

The actual source chain is:

1. Device/InputEspNow.cpp receives all channels from EspNowRcLink::Receiver;
   installed espnow-rclink/include/EspNowRcLink/Protocol.h defines RC_CHANNEL_MAX=7,
   hence eight channels. Input.cpp applies existing input.channel[i].map and
   publishes calibrated/filtered inputUs. ModelConfig.h swaps physical CH3/CH4
   into internal throttle/yaw; AUX indices 4..7 keep identity defaults.
2. Actuator.h::updateModeMask uses absolute internal inputUs channel indices,
   not AUX-relative offsets. The supplied aircraft assignments 4/5/7 leave 6
   unused according to the user; no new hardware dump was read to independently
   verify that particular saved mode configuration. No mode assignment or
   transmitter/ESP-NOW packet changed.
3. SerialManager::serviceFlow -> MotionEstimator::onFlow/updateControlVelocity
   keeps existing bias, Roll/Pitch/Yaw compensation, scale/mapping, height/dt,
   outlier and PT1 math. A new runtime-tail attitudeYaw field captures the same
   accepted finite IMU Euler yaw used for this velocity sample. This does not
   enlarge the legacy capture prefix or change gyro/fusion/filter computation.
4. SerialManager publishes latest coherent accepted IMU yaw in FlowHoldInput.yaw,
   alongside its original imuUs and the accepted FlowVelocitySample. The existing
   nonblocking mailbox transports this coherent configuration/sensor snapshot.
5. Controller::updateFlowHold reads the configured AUX index from that snapshot
   and the corresponding existing inputUs value. It checks actual channel count
   and finite RC range 880..2120. All existing arm/ANGLE/RX/failsafe/throttle and
   pilot gates still come from the existing controller path.
6. Control/FlowHold.h::update computes the existing eligibility/height/velocity
   gates first. FlowPositionHold updates position and optional velocity targets,
   excluding pilot-stick override from TRACKING eligibility. It additionally
   requires rotationValid, unretained timing and accepted velocity age <120 ms.
7. Existing FlowVelocityPi::update receives optional targetRight/Forward arguments;
   default target=0 preserves error=-velocity exactly, including signed zero.
   A nonzero target uses error=target-measured. Its gains, integration cadence,
   clamps and per-axis override/reset behavior are unchanged.
8. Existing ANGLE offsets in Controller::outerLoop, rate PID and mixer remain the
   only actuator path. No alternative motor/controller output was introduced.

The old FlowQuality::relativeX/Y is diagnostic body-axis integration without a
hold frame, so it was not reused as a control estimate. No second raw FLOW
velocity estimator was added. Position is owned only by the controller task;
status/Blackbox read its existing coherent telemetry publication.

All C++ paths above are under lib/Espfc/src unless stated otherwise. Current
FlowAttitudeValidity.h source has the user's **2.0 rad/s** yaw-rate guard. That
constant was preserved, rather than reverting to older documentation's 0.5.
The pre-existing reason label still contains yaw_rate_over_0_5rad_s; that file was
not changed by this task. Existing tests were adjusted to exercise the actual
current >2.0 guard. Calibration values, yaw coefficients, scale, PI gains, angle
limits, ToF behavior, activation delay, static yaw trim and motor settings remain
unchanged.

## CH7 and edge capture

Default flow_pos_aux_channel=6 means absolute ZERO-BASED internal AUX3, physical
CH7 with the stated/default AUX mapping. It does not mean AUX6 or channel 6 in
one-based notation. Requested ON is inputUs[6]>1700; exactly 1700 is OFF. Missing
channels/out-of-range AUX produce no position request. The same inputUs convention
as existing AUX modes is used, not an invented ESP-NOW payload field.

A valid low must be observed before a high edge can capture. Booting with CH7
already high does not auto-arm this layer. The feature must be enabled, VELOCITY_PI
selected, armed, ANGLE, receiver/failsafe healthy, airborne gate satisfied and all
velocity/IMU/height/timing/gyro/rotation/yaw requirements valid AT THE EDGE.
An edge occurring while blocked/disarmed is not deferred: toggle OFF then ON once
ready. This makes a disarmed bench incapable of enabling live position control.

On a qualifying OFF->ON edge:

* capture coherent current fused yaw as reference;
* set local position and target position to (0,0), clear local tracking state;
* skip the cached velocity sample already ending at/before capture; it must not
  contribute displacement that occurred before the anchor;
* reset both downstream live velocity PI axes for bumpless activation (their
  existing activation frame outputs zero), increment activation count once.

Holding CH7 high does not recapture. OFF removes position targets and safely
resets live PI at the actual position-mode exit; ordinary zero-velocity FLOW hold
continues under its existing gates. A later high edge defines a NEW zero. With
master enable=0, AUX movement alone does not reset the ordinary PI, including
after the feature has been disabled. DIRECT behavior remains unchanged.

Disarm, RX/failsafe failure or configuration revision changes discard the anchor
and require a new low/high capture. Switching other FLOW/source/calibration
configuration through existing revision mechanisms likewise requires recapture.
No hidden return to an earlier anchor is possible after those transitions.

## Coordinate frame and position math

AHRS body axes are **forward / left / up**, explicitly used by
MotionEstimator::fuseFlow and helper_3dmath.h quaternion/Euler rotation. Positive
Euler yaw turns forward toward left. FLOW accepted velocities are positive right
and forward. Local X is forward at capture; local Y is RIGHT at capture.

For d=sampleYaw-yawReference, c=cos(d), s=sin(d):

```
localVelocityX = c * forward + s * right
localVelocityY = -s * forward + c * right
positionX += localVelocityX * acceptedSample.dt
positionY += localVelocityY * acceptedSample.dt
```

Only a NEW accepted velocity.sequence with forward-moving sample timestamp can
integrate. Duplicate controller visits and cached timing-retained velocity do not
integrate or refresh lastGoodUs. Sample dt is the accepted FLOW interval, never
controller-loop dt or total wall time across missing observations. The fixed
reference is fused Euler yaw, not a new magnetometer heading or a new yaw estimator.
Euler +/-pi wrapping is harmless to sine/cosine; relative yaw text is the raw
current-reference difference and can jump by 2pi at the wrap.

At zero yaw: forward -> +local X, right -> +local Y.
At +90 degrees: forward -> -local Y (left), right -> +local X.
At -90 degrees: forward -> +local Y, right -> -local X.
Native tests compare these transforms to the project's actual
VectorFloat(forward,-right,0).getRotated(eulerQuaternion) and verify the inverse.

Outer control (targets remain zero):

```
errorX = -positionX
errorY = -positionY
localTargetX = clamp(kpX * errorX, -maxSpeed, +maxSpeed)
localTargetY = clamp(kpY * errorY, -maxSpeed, +maxSpeed)
bodyTargetForward = cos(currentYaw-reference)*localTargetX
                  -sin(currentYaw-reference)*localTargetY
bodyTargetRight   = sin(currentYaw-reference)*localTargetX
                  +cos(currentYaw-reference)*localTargetY
```

The independent clamps apply in LOCAL axes; simultaneous diagonal commands can
have norm sqrt(2)*maxSpeed and a body component up to that norm. No angle-limit
or existing PI-authority increase occurs. Default zero gains allow tracking but
produce no return-to-anchor velocity.

Pilot Roll/Pitch stick override still resets/disables only the corresponding
velocity PI axis. It does not erase position or prevent accepted velocity tracking.
The overridden axis receives zero target; the other may continue. Releasing the
stick allows return toward the SAME captured anchor; OFF cancels that behavior.
Outer active means targets are eligible; actual per-axis PI-active and override
flags separately show whether either target is being acted upon.

## Invalid/lost behavior

Bad/stale FLOW, height, IMU, timing/retained timing, gyro/rotation, outliers,
nonfinite yaw/velocity, source/revision gates and ordinary controller gates never
integrate position. Position is frozen and outer requests are zero while blocked.
No fabricated zero sample or interpolation fills an unobserved interval.

At **250000 us since capture/last accepted position sample**, valid becomes false,
losses increments once and outer targets remain zero. Even if good velocity
arrives on that boundary or later, the old anchor stays LOST. A new CH7 OFF->ON
is required. The feature does not renew freshness by repeatedly visiting a cached
velocity, an invalid frame or an AUX-high request. Sequence/time regression and
nonfinite accumulation also latch loss. Micros wrap uses unsigned differences
and signed half-range ordering, as in the existing estimator.

Brief loss <250 ms can resume from the frozen estimate when a new accepted sample
returns. Motion during invalid frames is unobserved and is NOT reconstructed;
this is a bounded experimental compromise, not a claim that the position remains
exact. Existing velocity PI/filter safety resets remain authoritative. Existing
parser timing retention may hold an already computed PI correction on a duplicate
accepted sequence, but the outer layer supplies no new position target during
that condition and never reintegrates the cached sample. A lost/exit event resets
the live PI, then normal zero-target FLOW remains available once its gates permit.

The system inherits FLOW scale/bias error, filter lag, host timestamp uncertainty,
height error and fused yaw drift. It cannot provide long-term absolute positioning
or detect actual translation during missing measurements. No real flight or
position-hold improvement is proven by these tests.

## Settings and persistence

| CLI setting | Default | Valid range / units |
| --- | --- | --- |
| flow_pos_hold_enable | 0 | integer 0 or 1 |
| flow_pos_kp_x | 0 | finite 0..2, 1/s, local forward |
| flow_pos_kp_y | 0 | finite 0..2, 1/s, local right |
| flow_pos_max_speed_mps | 0.25 | finite 0.01..1 m/s per local axis |
| flow_pos_aux_channel | 6 | integer 4..15, absolute internal zero-based AUX index |
| flow_pos_aux_threshold | 1700 | integer 1000..2000 us, strict greater-than ON |

An index beyond the actual received channel count is safely unavailable. No new
position gain is installed automatically. Changing configuration uses the existing
FlowHoldConfig revision/reset path. Existing zero-target PI callers retain their
optional-target default and do not need source changes.

ConfigStorage now writes schema **v16**. FlowPositionSettings is a 24-byte append
AFTER the existing v15 FlowYawSettings. V1..V15 exact-prefix migrations preserve
existing FLOW/yaw calibration/trim and all other settings; new position fields
initialize OFF/zero gains/default AUX/speed. Invalid new position settings reset
only the new block to safe defaults. Old sizes/versions remain strictly checked.
Model::preSave/postLoad uses normal save/reboot semantics; no automatic save was
added or executed. Keep a complete dump before a future manual save/rollback,
since older firmware does not understand a v16 record.

## Read-only CLI status

flow_position_status uses the existing serial-owned controller telemetry snapshot
and shared CLI scratch buffer. No capture reset, estimator write, wait or per-call
allocation occurs. Settings, state and sample details refer to that snapshot;
snapshot_age_us exposes stale diagnostics. accepted_age_us=4294967295 means no
position state has ever been initialized. Historical coordinates remain visible
but invalid after cancellation/disarm until the next zero capture.

Example DISARMED bench output (illustrative, not a hardware result):

```
FLOWPOSITION enable=1 aux_channel=6 aux_threshold=1700 aux_raw=1900 channel_present=1 requested=1 active=0 anchored=0 position_valid=0 activations=0 losses=0 reason=disarmed downstream_reason=disarmed snapshot_age_us=1000
yaw_reference_rad=0 current_yaw_rad=0.2 relative_yaw_rad=0.2 position_x_m=0 position_y_m=0 target_position_x_m=0 target_position_y_m=0 error_x_m=0 error_y_m=0 local_velocity_x_mps=0 local_velocity_y_mps=0 local_target_x_mps=0 local_target_y_mps=0 requested_body_right_mps=0 requested_body_forward_mps=0 PI_target_right_mps=0 PI_target_forward_mps=0 measured_right_mps=0 measured_forward_mps=0 kp_x=0 kp_y=0 max_speed_mps=0.25 accepted_sequence=0 accepted_age_us=4294967295 lost_timeout_us=250000 frame=local_X_forward_Y_right
```

The requested body values are outer requests. PI_target fields are the actual
arguments passed to each live PI after per-axis pilot gating; duplicates do not
run a second PI integration. Existing flow_velocity_status and PI text diagnostics
now report their actual targets instead of hardcoded zero descriptions.

## Append-only Blackbox mode

FLOW_POSITION is appended as **debug_mode 81**; existing mode IDs/layouts are
unchanged in both Espfc and Betaflight-compatible enums. Existing log status maps
it as the new internal FlowLog::POSITION=8 (distinct from debug_mode ID 81).
All metric values saturate to signed [-32767,+32767]; no float wraps into int16.

| Channel | Meaning |
| --- | --- |
| debug[0] | position local X, mm, forward at anchor |
| debug[1] | position local Y, mm, right at anchor |
| debug[2] | requested local X target velocity, mm/s |
| debug[3] | requested local Y target velocity, mm/s |
| debug[4] | actual PI right velocity target argument, mm/s |
| debug[5] | actual PI forward velocity target argument, mm/s |
| debug[6] | flags and POSITION reason below; decode as uint16 |
| debug[7] | low 10 bits accepted position sequence; high 6 bits EXISTING FlowActiveGateDiagnostics::block reason |

Flags in uint16(debug[6]): bit0 AUX requested, bit1 anchor exists, bit2 position
valid, bit3 outer active, bit4 Roll PI active, bit5 Pitch PI active, bit6 Roll
pilot override, bit7 Pitch pilot override; bits8..12 position reason; bit13
channel available, bit14 armed, bit15 aggregate receiver/failsafe healthy.
Sequence low10 wraps every 1024 samples; use transitions, timestamps and CLI full
32-bit accepted sequence. Its changes identify actual accepted position updates.

Position reason codes: 0 off, 1 disabled, 2 need OFF->ON, 3 disarmed, 4 receiver,
5 configuration reset (reserved), 6 other input gate invalid, 7 lost/recapture,
8 zero gains, 9 active, 10 AUX unavailable, 11 timing-retained accepted velocity,
12 rotation compensation required, 13 yaw invalid, 14 accepted velocity >=120 ms.
Decode the existing downstream reason with uint16(debug[7])>>10 and its unchanged
FlowActiveGateDiagnostics::Reason table. This distinguishes height/IMU/timing/gyro/
rotation/airborne and other parent causes instead of hiding them behind code 6.
The same mode therefore shows the zero-capture edge, local drift, requested
return direction, actual PI targets and per-axis application or rejection.

## Files and verification

Runtime: Control/FlowPosition.h (new), Control/FlowHold.h, Control/FlowVelocity.h,
MotionEstimator.h, SerialManager.cpp, Controller.cpp, Cli.h, Model.h, ModelConfig.h,
Storage.h, Blackbox/FlowLog.h, Blackbox/FlowVelocityPiDebug.h and
Blackbox/Blackbox.cpp under lib/Espfc/src; append-only debug enum in
lib/betaflight/src/platform.h. Existing unrelated worktree changes were preserved.
No receiver/transmitter protocol, attitude/yaw estimator, gyro compensation,
height/ToF, PWM, motor order/pins, PID/PI tuning or yaw guard source was edited.

Native tests: test/test_flow_velocity/position_hold_tests.h (new), registered by
test_flow_velocity.cpp. Ten grouped tests cover all requested edge/hold/recapture,
new-sequence right/forward integration, project-quaternion +/-90-degree transforms,
return direction/clamps, zero-target compatibility, nonzero PI target reception,
per-axis override tracking, every independent input gate, short freeze, exact
250 ms expiry/latching, disarm/failsafe/nonfinite safety, micros wrap, persistence,
v15 prefix preservation, Blackbox flags/units/saturation and REAL Controller CH7
selection (neighbors 5/7 high do not activate; six received channels means no CH7).
The nonfinite PI-target API and absence of delayed reset after feature disable
are also checked. Old assertions were adapted only to schema v16 and the user's
already changed 2.0 rad/s guard, not used to change tuning.

```
pio test -c test/all_native.ini -e native
pio run -e esp32s3
git diff --check
```

Final full native suite: **494/494 PASS, 15 groups**. ESP32-S3 release build:
**SUCCESS**. Static RAM **258632 / 327680 bytes**, flash
**1145969 / 6553600 bytes**. `git diff --check`: **PASS**.

Actual Xtensa frames: Cli::execute **928 bytes / 1536 budget** (previous 912),
FlowHold::update **2896 bytes** (previous documented 2672),
FlowPositionHold::update **80 bytes**, Controller::updateFlowHold **80 bytes**,
Controller::outerLoop **96 bytes**, SerialManager::update **1552 bytes**,
GyroSensor::read **80 bytes**. Individual frames are not full nested task-stack
or hardware high-water measurements. No new fixed heap allocation was needed;
existing production gyro/history arrays and capture storage were not enlarged.

Logs: .pio/position-native.log and .pio/position-build.log.
No new allocation, resize, producer wait or new thread was added by this feature.

## FIRST PROP-OFF BENCH TEST

1. Remove all propellers. Keep disarmed, ARM switch OFF. Do not run motors.
   Record terminal output and a full dump. Leave CH7 low.
2. Read defaults (no save):

   ```text
   build_info
   get flow_pos_hold_enable
   get flow_pos_kp_x
   get flow_pos_kp_y
   get flow_pos_max_speed_mps
   get flow_pos_aux_channel
   get flow_pos_aux_threshold
   flow_position_status
   ```

3. Temporary zero-gain switch/status test, still DISARMED:

   ```text
   set flow_pos_hold_enable 1
   set flow_pos_kp_x 0
   set flow_pos_kp_y 0
   flow_position_status
   ```

4. Toggle CH7 low/high/low. At each position run flow_position_status. Confirm
   aux_channel=6, aux_raw crosses 1700, requested follows CH7; toggle CH6/CH8
   separately to verify neither controls this request. active and position_valid
   must stay 0 while disarmed. Turning/yawing the aircraft must never arm/activate
   this layer. Current fused yaw may be observed in the status, not a live anchor.
5. Optional diagnostic selection, without saving:

   ```text
   set debug_mode FLOW_POSITION
   get debug_mode
   flow_log_status
   ```

   Preserve the previous debug mode for restoration; existing logger enable/
   save requirements still apply. Do not save/reboot solely to run motors.
6. Restore feature OFF:

   ```text
   set flow_pos_hold_enable 0
   flow_position_status
   ```

   Restore the previous debug mode if changed. Do NOT save or set nonzero position
   gains for this first check. Active anchor/return dynamics require a separately
   authorized controlled test; this disarmed bench only validates switches,
   diagnostics and no unintended activation. Native tests verify active math/
   routing, but do not prove physical position-hold safety or performance.
