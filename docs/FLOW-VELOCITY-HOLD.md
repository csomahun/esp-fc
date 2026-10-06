# FLOW velocity hold: implementation and operating guide

Automatic height and the v4 takeoff gate are now documented in [HEIGHT-ESTIMATOR.md](HEIGHT-ESTIMATOR.md); its source-selection and migration details supersede the earlier barometer-only description below.

This extends the existing MotionEstimator and FLOW HOLD V2. It is a velocity
hold, not a position controller. DIRECT remains the default and the existing
14 settings, mapping, filtering, gains, limits and disarmed capture are retained.
The new PI cannot operate with its fresh defaults: enable=0, mode=DIRECT,
physical scales=0 and PI gains=0. Rotational compensation defaults OFF with an
all-zero calibration matrix. No physical calibration values are guessed.

The motor order remains M1/GPIO12 right rear, M2/GPIO13 right front, M3/GPIO21
left rear, M4/GPIO14 left front. No mixer, motor mapping, receiver mapping,
attitude/rate PID implementation or tuning is changed. The existing ANGLE
setpoint-addition hook is reused. Firmware is not flashed by this work.

## 1. Startup calibration and persistence

The existing nonblocking startup state machine is retained:

`boot invalid -> 1.5 s settling -> collect 100 usable samples -> success/done`

On failure: `invalid -> 1 s retry wait -> collect again`. Automatic attempts
wait while armed and abort if armed during collection, without changing arming
logic. At ~25 Hz, collection needs ~4 seconds after the settling interval.
The first success permanently latches startup completion for that boot.
Handling, motion, capture, flight and diagnostic resets do not restart it.

Usable samples are unique parser-valid isolated FLOW frames with reliable
host timing, age <250 ms and finite X/Y. Invalid/unreliable samples are excluded
and counted. Each attempt must obtain 100 usable samples before its 8-second
deadline. Welford mean and population standard deviation are calculated for
both axes. Finite statistics and per-axis stddev <=100 raw counts are required.
The existing 100-count spread bound is unchanged, comfortably above the reported
stationary spreads (X 8..31, Y 23..48). It is not a motion detector or a sensor
quality specification. Insufficient data fails as timeout/timeout_invalid_samples;
nonfinite statistics and excessive spread fail separately. Short excluded data
gaps do not by themselves fail an attempt; they cannot contribute samples.

`flow_calibrate_zero` explicitly invalidates the current calibration and starts
a replacement. After startup success, a later failed manual attempt requires
another manual command; it does not reactivate automatic retries. Neither biases
nor validity, filter/integrator state, buffers or counters are stored in EEPROM.
Every boot starts invalid. FLOW corrections remain gated off until calibrated.

`flow_calibration_status` includes calibration_valid, calibration_in_progress,
startup_calibration_done, samples_collected/rejected, biases/stddevs,
last_result, failure_reason, retry_pending and startup_phase.

EEPROM version is now **3**. The v1 prefix and the v2 56-byte FlowHoldSettings
block are unchanged. A separate 84-byte FlowVelocitySettings block is appended.
On ESP32-S3 the payload grows **1148 -> 1232 bytes**, plus the existing 4-byte
header, within the unchanged 2048-byte EEPROM reservation.

- v1: require exact 1092-byte target prefix; initialize both new blocks safely.
- v2: require exact 1148-byte target prefix; retain all 14 FLOW settings,
  including saved invert_y=1; initialize velocity settings safely.
- v3: require exact current size and validate both blocks.
- Unknown versions/sizes are rejected as before. Corrupt v3 velocity settings
  reset that block and disable FLOW HOLD, preserving unrelated configuration.
- Normal preSave/postLoad copies the settings through ModelConfig and the
  existing EEPROM.commit mechanism. There is no additional EEPROM backend.

Fresh invert_y remains its previous default; your saved verified invert_y=1 is
preserved. Tested flight values are not installed as firmware defaults.

## 2. Estimator reuse, units and coordinate definitions

The existing MotionEstimator::onFlow consumes the same UART samples, bias,
height and timing as before. MotionEstimator::predict consumes the existing
filtered/aligned gyro/AHRS mailbox; there is no second sensor read, AHRS or task.
The added controlVelocity snapshot is passed through the existing nonblocking
controller mailbox. The older world/IMU fusion diagnostics remain diagnostic:
the PI uses the new body-relative optical velocity, not drifting integrated
accelerometer velocity. When configured, the old world conversion reuses the
same compensated/mapped body conversion. Its historical provisional signs were
corrected to the user's verified measurements, with corresponding tests updated.

Verified translation:

| Aircraft motion | Raw source | Mapped image motion | Velocity | Corrective angle |
| --- | --- | --- | --- | --- |
| RIGHT | X negative | lateral negative | lateral positive | roll negative/left |
| LEFT | X positive | lateral positive | lateral negative | roll positive/right |
| FORWARD | Y positive | longitudinal negative | longitudinal positive | pitch negative/nose up |
| BACKWARD | Y negative | longitudinal positive | longitudinal negative | pitch positive/nose down |

This table uses swap_xy=0, invert_x=0, invert_y=1. Positive project roll is right
bank; positive pitch lowers the nose. The aligned gyro is rad/s on those axes.
The AHRS world diagnostic uses body forward/left/up; control velocity is instead
**right-positive lateral and forward-positive longitudinal, in m/s**, conditional
on measured radians/count scale calibration.

For sensor axes X/Y:

```
cX = rawX - biasX
cY = rawY - biasY
rX = rotXRoll * deltaRoll + rotXPitch * deltaPitch
rY = rotYRoll * deltaRoll + rotYPitch * deltaPitch
tX = cX - rX
tY = cY - rY
sX = (invertX ? -tX : tX) * scaleX
sY = (invertY ? -tY : tY) * scaleY
angularLateral      = swapXY ? sY : sX
angularLongitudinal = swapXY ? sX : sY
vLateralRaw      = -angularLateral      * height / dt
vLongitudinalRaw = -angularLongitudinal * height / dt
```

Rotation coefficients are **signed raw counts/radian**, before axis mapping;
scaleX/Y are positive radians/count magnitudes. Subtracting in sensor axes then
mapping is equivalent to mapping both raw and rotational terms before subtraction.
There is no hard-coded gyro-to-camera sign or cross-axis assumption. With
compensation disabled, rX=rY=0. With it enabled, both matrix rows must have at
least one nonzero coefficient and gyro timing must be valid; otherwise velocity
is invalid. `rotation_comp_valid` means a configured matrix and usable timing,
not proof that the physical model has been calibrated correctly.

Gyro increments use trapezoidal integration of filtered gyro samples over each
host FLOW reception interval. Coverage must agree with the FLOW dt within 5 ms;
individual gyro gaps >10 ms invalidate rotational timing. The IMU must be fresh
(<50 ms). Integration is bounded when FLOW stops. The records expose gyro dt,
FLOW dt and the last gyro timestamp so endpoint skew is measurable. The existing
IMU mailbox normally updates at the fusion/accelerometer rate (~500 Hz).
**Reception timing is not the sensor's optical exposure timestamp.** Module
latency, jitter, unknown internal compensation, pivot translation and effective
integration windows still require bench characterization; a constant matrix
cannot automatically fix an unknown delay.

Height selection reuses flow_height_override_m: a finite positive override
wins; zero selects the existing valid barometer startup-relative height.
Configuration rejects negative/nonfinite overrides. No default height is
invented. Height must be finite and in **[minHeight,maxHeight]**, initially
**[0.1,3.0] m**, and source age <250 ms. Invalid height invalidates velocity and
PI. An out-of-bounds override is invalid; it does not silently fall back to baro.
The source reports OVERRIDE, BARO_STARTUP_RELATIVE, or INVALID. Barometric
startup-relative altitude is not a terrain rangefinder and does not know the
camera's initial clearance above the floor. A measured-height override is useful
for bench work but is not an automatically valid flight height.

New velocities update on usable FLOW frames, nominally ~25 Hz, with dt in
**[5,120] ms**. Batched packets have no recoverable exposure timestamps and are
rejected for control. Additional gates: fresh calibration/IMU, finite values,
|roll| and |pitch| <=20 degrees, |yaw rate| <=0.5 rad/s, and per-window roll/pitch
increments <=0.35 rad. A raw per-axis velocity magnitude above maxSpeed
(default 2 m/s) rejects the sample and clears filter history. The existing PT1
filter primitive runs with actual dt and default 3 Hz. Two consecutive usable
updates are needed after reset/rejection before velocity becomes valid. No
raw-count deadband is applied to this physical estimator. DIRECT retains its
own unchanged deadbands and filters.

Velocity becomes stale at 120 ms, and the controller also enforces the existing
configured FLOW timeout (default 120 ms). Height/IMU/attitude loss invalidates
already-held velocity between FLOW frames. A stale serial heartbeat (50 ms)
also gates corrections off. Settings changes reset history through the existing
revision mechanism.

## 3. Velocity PI

For each body axis, target velocity is zero while that stick is centered:

```
error = -measuredVelocity
P = kp * error
candidateI = clamp(I + ki * error * dt, -iLimit, +iLimit)
```

Accept candidateI unless it would increase saturation beyond the corresponding
angle limit; integration in the unwinding direction is allowed. Then
`correction = clamp(P + I, -angleLimit, +angleLimit)`.

kp units: degrees/(m/s); ki: degrees/m; integral/limits/output: degrees.
Each integrator advances only once per new accepted FLOW sequence (~25 Hz).
The controller checks gates at its normal loop rate and holds the last output
between fresh samples. Duplicate frames cannot repeatedly integrate.

Actual output and I reset to zero on disable, disarm, non-ANGLE/gimbal mode,
invalid receiver/failsafe, low throttle, invalid calibration, stale/invalid FLOW,
height/velocity/IMU loss, invalid dt, zero gains/limit, or configuration revision
change. Roll stick override resets only the lateral PI; pitch override resets
only longitudinal PI. Returning to center waits for a new sample, preventing a
stored-integral kick. Limits are independently clamped and cannot be configured
above 1 degree in this first implementation.

Corrections use the unchanged existing hook:
`base desired angle + FLOW correction -> attitude PID -> rate PID -> mixer`.
No existing PID tuning is modified. Disarmed preview is proportional-only and
uses no live integral; it never enters motor control. FLOW HOLD capture remains
disarmed and observational. DIRECT mode ignores the new velocity/rotation path.

## 4. New/persisted CLI settings

Normal `set name value`, `save`, `reboot`, `get flow_` apply. Mode accepts either
DIRECT/VELOCITY_PI or 0/1; `get` displays its numeric value.

| Parameter | Default | Range / meaning |
| --- | ---: | --- |
| flow_hold_control_mode | 0 | 0 DIRECT, 1 VELOCITY_PI |
| flow_rot_comp_enable | 0 | 0/1 |
| flow_vel_kp_x / flow_vel_kp_y | 0 | 0..5 deg/(m/s) |
| flow_vel_ki_x / flow_vel_ki_y | 0 | 0..2 deg/m |
| flow_vel_i_limit_x / flow_vel_i_limit_y | 0.25 | 0..1 deg |
| flow_vel_max_roll_deg / flow_vel_max_pitch_deg | 1 | 0..1 deg |
| flow_scale_x / flow_scale_y | 0 | 0..0.1 rad/count; zero invalidates velocity |
| flow_rot_x_roll / flow_rot_x_pitch | 0 | -100000..100000 raw X counts/rad |
| flow_rot_y_roll / flow_rot_y_pitch | 0 | -100000..100000 raw Y counts/rad |
| flow_min_height | 0.1 | 0.05..10 m, <= max height |
| flow_max_height | 3 | min height..10 m |
| flow_height_override_m | 0 | 0..10 m; zero selects baro |
| flow_vel_lpf_hz | 3 | 0.1..10 Hz |
| flow_vel_max_mps | 2 | 0.1..5 m/s rejection bound |

The existing scale/min-height/override CLI names now use this persisted block.
The old world-fusion flow_vel_correction_gain and flow_stream_hz remain runtime
diagnostic settings and do not set PI gains. All existing 14 V2 parameters remain
persistent; no user test gains, axis choices or motor pins become new defaults.

New commands: flow_velocity_debug/status, flow_log_status,
flow_rot_capture <1..10>, flow_rot_capture_status, flow_rot_capture_cancel.
Existing flow_debug, flow_hold_debug/stream/capture, flow_calibrate_zero and
flow_calibration_status remain. FLOW HOLD debug/stream now identify control mode
and expose PI P/I terms; velocity_debug includes the full processing snapshot,
height, timing, gyro integrals, validity/reason and P-only preview.

Rotation capture works through native USB or hardware UART. It stores at most
256 FLOW-aligned records in fixed RAM, independently of physical scale settings;
no rows print while collecting. Excess frames are counted as dropped, without
overwriting memory. After the duration it dumps one bounded row per serial visit
through the CLI, only while disarmed; arming aborts and discards it. USB dumping
can wait for the host, but happens after sampling and disarmed. Capture/streams
are mutually exclusive. No bias, calibration matrix or controller state is
changed or saved by capture.

Each FLOWROT record includes FLOW timestamp/sequence, last gyro timestamp/age,
raw/bias/corrected X/Y, window-average gyro roll/pitch rad/s, FLOW and gyro dt,
integrated roll/pitch radians, FLOW timing validity, gyro timing validity and
calibration validity. Summing corrected counts and angle increments offline
gives cumulative FLOW and gyro motion over selected valid windows.

## 5. Blackbox audit and exact field mappings

`Blackbox::update()` runs after controller/mixer work in the existing PID task.
`updateData()` supplies `lib/betaflight/src/blackbox/blackbox.c`, which emits
standard self-described I/P/S/event frames. Keyframes are approximately every
32 ms. For CLI blackbox_rate 1..4, the main log rate is loopRate / 2^rate:
with a 1000 Hz loop, rate=3 means approximately 125 Hz. FLOW/PI values repeat
between their ~25 Hz updates, while gyro/rate/PID/motor values reflect each log
sample. The existing unusual >4 rate conversion is retained, not redefined.

Backends already present:
- blackbox_dev=3: serial stream, no onboard file; requires external binary
  recorder. This integration admits only an exclusive hardware UART Blackbox
  port, rejecting USB/WiFi/shared CLI for the nonblocking path.
- blackbox_dev=1: existing ESP32 raw flash partition logger, built for S3.
  The current default_16MB partition table has SPIFFS data at 0xc90000, size
  0x360000. The logger uses that partition as raw storage, not a filesystem.
  Its 128-byte buffer and routine named flashfsFlushAsync ultimately perform
  synchronous flash writes. It is NOT claimed nonblocking or recommended for
  this timing-sensitive first test. Its format/download support is unchanged.

Serial buffering previously could call a blocking write when full. It now uses
an owned 4096-byte fixed ring: enqueue never writes, and flush pumps at most 64
bytes only within queried ESP32 UART TX-ring capacity with 64 bytes reserved
for driver overhead. No flush/wait loop is added. Overflow drops bytes and is
reported; a log with dropped_bytes >0 is incomplete and must not be used as a
lossless oscillation record. Control never waits for a recorder. At 460800 baud,
8N1, nominal link capacity is 46080 bytes/s; monitor drops and reduce log rate
if needed. Native USB CLI remains available while UART0 logs.

No arbitrary Blackbox fields or frame encoding changes were introduced.
Five explicit debug modes append to the project's mode list; existing modes
and their channels are unchanged. Standard debug[0..7] are filled directly from
a controller-owned coherent snapshot, without writing controller state or
reusing the serial-task telemetry mirror. Existing binary schema is retained.
Blackbox Explorer can decode the standard fields; an upstream viewer may show
unrelated labels/scaling for these new IDs, so inspect raw debug indices or export
CSV using the mappings below. GUI compatibility has not been hardware-tested.

Standard fields retained: timestamp, RC roll/pitch/throttle, desired rates,
gyro, inner PID P/I/D/F, motor[0..3], accelerometer, barometer and other enabled
fields. `blackbox_mask=0` keeps them and debug logging enabled. Motor[0..3] are
M1..M4 in the current verified mapping. These are commanded outputs, not physical
motor RPM unless existing telemetry/RPM logging is also available.

| debug index | FLOW_PITCH | FLOW_LATERAL |
| --- | --- | --- |
| 0 | raw longitudinal source counts (Y with swap=0) | raw lateral source counts (X with swap=0) |
| 1 | corresponding bias counts | corresponding bias counts |
| 2 | corresponding rotational counts | corresponding rotational counts |
| 3 | filtered longitudinal velocity *1000 | filtered lateral velocity *1000 |
| 4 | pitch correction degrees *1000 | roll correction degrees *1000 |
| 5 | base pitch degrees *100 | base roll degrees *100 |
| 6 | measured pitch degrees *100 | measured roll degrees *100 |
| 7 | flags/age word | flags/age word |

Reconstruct prioritized pitch fields in one log:
`corrected = debug0-debug1`, `translation = corrected-debug2`, apply the saved
source inversion/swap for mapped counts, velocity=`debug3/1000`, velocity error
is its negative, correction=`debug4/1000`, base=`debug5/100`,
**final pitch=base+correction**, measured pitch=`debug6/100`. Standard fields
supply desired pitch rate, gyro pitch, throttle and M1..M4. PID terms are logged
in the existing *1000 units before TPA; actual pitch output is their sum/1000
multiplied by the existing TPA factor derived from logged throttle and saved TPA
settings. FLOW_PI below logs actual post-TPA output directly. Save a CLI `dump`
with each recording to retain settings needed for reconstruction.

Flags/age: reinterpret debug7 as unsigned 16 bits; high byte is FLOW age ms
saturated at 255. Low bits: 0 parser FLOW valid, 1 calibration valid, 2 velocity
valid, 3 rotation valid, 4 height valid, 5 axis hold active, 6 output saturated,
7 pilot axis outside deadband. Negative displayed values are ordinary packed
bit patterns, not negative age.

Mode IDs are FLOW_PITCH=63, FLOW_LATERAL=64, FLOW_PI=65, FLOW_HEIGHT=66,
FLOW_ROTATION=67 in both firmware enum definitions.

Other modes, indices 0..7 in order:

- FLOW_PI: roll P, roll I, pitch P, pitch I (all degrees*1000), actual roll
  output*1000, actual pitch output*1000, roll flags/age, pitch flags/age.
- FLOW_HEIGHT: height cm, FLOW dt *10000, unfiltered lateral mm/s,
  unfiltered longitudinal mm/s, source (0 invalid/1 override/2 baro), gyro dt
  *10000, gyro timing valid, pitch flags/age.
- FLOW_ROTATION: raw X, raw Y, corrected X, corrected Y, integrated roll*10000,
  integrated pitch*10000, FLOW dt*10000, pitch flags/age. Standard gyro remains
  available; use FLOWROT capture for full-resolution synchronized bench data.

All debug values round and saturate to signed 16-bit. Bias/rotational counts
therefore have one-count precision; angles and velocity use the scaling above.
The complete high-priority pitch chain is recorded/reconstructible together;
independent lateral, exact PI terms and additional height diagnostics require
separate selected modes/runs. This is an explicit eight-channel tradeoff, not
an assertion that all requested fields fit simultaneously.

`flow_log_status` reports backend, readiness, configured debug mode, active FLOW
mapping, rate, debug-field-mask enablement, queued bytes and dropped bytes.
Readiness means configured/available, not necessarily currently armed/recording.
Use NORMAL mode and arming state to identify actual flight recording.

## 6. Safe bench procedure: propellers removed

1. Keep the aircraft stationary during every startup. In native USB CLI:

   ```text
   set flow_hold_enable 0
   set flow_hold_swap_xy 0
   set flow_hold_invert_x 0
   set flow_hold_invert_y 1
   set flow_hold_control_mode DIRECT
   set flow_rot_comp_enable 0
   save
   reboot
   ```

2. Reconnect while stationary; run flow_calibration_status until valid=1,
   startup_calibration_done=1, samples_collected=100. Check both spread values.
   A failure keeps corrections disabled and retries. Run flow_velocity_debug:
   scale_unconfigured is expected until physical scales are measured. No fake
   velocity or assumed rotation coefficient should appear.

3. Record pure roll, then separately pure pitch, returning to rest between runs:

   ```text
   flow_rot_capture 5
   flow_rot_capture_status
   flow_rot_capture 5
   ```

   Start each movement during that command's five-second silent interval, then
   keep still while it dumps. Copy each FLOWROT block to a separate text file
   labeled axis, direction, height and pivot. Repeat both directions, slowly and
   at more than one rate. Rotate about/near the optical center to minimize
   translation; a lever arm can otherwise masquerade as rotational sensitivity.
   Also record a stationary baseline and independent pure translations. Use
   flow_rot_capture_cancel to discard an attempt. Do not recalibrate zero while
   moving. No coefficient is automatically fitted or saved.

4. Only use rows with calibration and both timing flags valid. Compare sums of
   corrected X/Y to integrated roll/pitch. Fit the two matrix rows across repeated
   pure-axis records, then validate on separate mixed motion. Expose cross-axis
   coupling instead of forcing the off-diagonal terms to zero. Check lag using
   timestamps and gyro windows; inconsistent scale/sign/delay means do not enable
   compensation yet. Do not infer translation scale automatically from one
   rotational sweep: the module's internal processing is unknown.

5. Determine positive translation scales using measured displacement, measured
   height, cumulative mapped corrected counts, and negligible rotation. For a
   calibrated image-increment model, scale approximately equals
   `-displacement / (height * summed mapped counts)`. Repeat at several heights,
   speeds and both signs; inconsistent results invalidate the m/s assumption.
   Enter only measured values (placeholders below are NOT literal commands):

   ```text
   set flow_scale_x <measured positive radians/count>
   set flow_scale_y <measured positive radians/count>
   set flow_rot_x_roll <measured signed counts/radian>
   set flow_rot_x_pitch <measured signed counts/radian>
   set flow_rot_y_roll <measured signed counts/radian>
   set flow_rot_y_pitch <measured signed counts/radian>
   set flow_height_override_m <measured bench height within bounds>
   set flow_rot_comp_enable 1
   set flow_hold_control_mode VELOCITY_PI
   set flow_vel_kp_x 0.1
   set flow_vel_kp_y 0.1
   set flow_vel_ki_x 0
   set flow_vel_ki_y 0
   ```

6. Keep flow_hold_enable=0 and stay disarmed. Use flow_velocity_debug and
   flow_hold_capture 3 for separate RIGHT/LEFT/FORWARD/BACKWARD movements.
   Verify the table above, sensible velocity scaling, near-zero translational
   velocity in repeated pure rotations, height/source validity, and opposing
   P-only preview signs. Actual corrections and live I must remain zero while
   disarmed. Preview verifies the proportional direction; host tests verify live
   integral/reset/anti-windup behavior. Unplug/stale FLOW must invalidate velocity.

7. Verify logging below, first disarmed with props removed. Check that raw data,
   correction, base/final attitude, gyro and motor fields decode, timestamps
   advance and dropped_bytes stays zero. Check normal loop/gyro/FLOW rates with
   status/flow_debug before and after logging. Build/host tests cannot establish
   physical loop-rate preservation, polarity calibration or absence of oscillation.

## 7. Enable, start, stop and export logging

For the recommended external recorder, connect FC GPIO43 TX -> a suitable
3.3 V USB-UART receiver RX, plus common GND. Leave bridge TX/DTR/RTS unconnected;
use native USB for Configurator CLI. No motor, FLOW GPIO7 or IR GPIO9 pin is moved.
This deliberately dedicates UART0 to Blackbox instead of hardware-UART CLI.
Record its previous configuration first if you need to restore it later.

```text
set serial_0 128 460800 460800
set blackbox_dev 3
set blackbox_rate 3
set blackbox_mask 0
set blackbox_mode NORMAL
set debug_mode FLOW_PITCH
save
reboot
```

At a 1000 Hz loop this requests 125 Hz logging. Check flow_log_status after
reboot: hardware UART backend ready, FLOW mapping selected, debug fields enabled,
zero drops. Existing UART0 pins 43/44 are retained; no serial remap command is
needed. Save a CLI dump as the recording's settings sidecar.

Host recorder (requires Python with pyserial; PlatformIO's Python already has
it). Replace COM8 with the external bridge, not the flight controller native USB:

```text
python tools/capture_blackbox.py --port COM8 --baud 460800 --seconds 120 --output first-flight.bbl
```

The script only receives bytes, never sends commands or flashes. It refuses to
overwrite an existing output file. Start it BEFORE power-on/arming so headers
are captured. Native CLI exit/reboot restarts calibration: leave the craft
stationary again until startup completes, then operate through the receiver.
NORMAL mode starts a flight log on arm. Disarm ends it after the existing
approximately 500 ms tail; allow another second to drain UART, then stop host
recording with Ctrl-C or its duration timeout. Open the resulting .bbl in
Blackbox Explorer and export raw CSV for the debug mappings above. These serial
logs are already on the host; they cannot be downloaded later from onboard flash.

For a props-removed disarmed logging check, temporarily save blackbox_mode ALWAYS,
start the recorder before reboot, and make a short bench recording. Stop the host
recorder afterward; restore NORMAL, save and reboot before flight. ALWAYS keeps
firmware logging until reboot/reconfiguration, so a timed host capture may end
mid-log and lack an end event; the next flight should use a fresh NORMAL log.
FLOW_ROTATION may be selected for bench Blackbox data; FLOWROT CLI capture is
higher precision and requires no logger hardware. Change debug modes before a
recording and save/reboot, not during it.

The existing internal flash backend and MSP dataflash download path remain
available, but are not the recommended nonblocking first-flight procedure.
Do not erase onboard logs as part of these instructions. Export/back up existing
logs before any later erase operation.

## 8. Conservative first flight (only after measured calibration passes)

No PI flight should be attempted now solely on the basis of synthetic tests:
the actual scales and rotational matrix are still unmeasured. First obtain the
bench evidence above, including the correct compensation timing and a meaningful
height source for flight. Remove a bench override before using live height:

```text
set flow_height_override_m 0
set flow_hold_control_mode VELOCITY_PI
set flow_rot_comp_enable 1
set flow_vel_kp_x 0.1
set flow_vel_kp_y 0.1
set flow_vel_ki_x 0
set flow_vel_ki_y 0
set flow_vel_i_limit_x 0.1
set flow_vel_i_limit_y 0.1
set flow_vel_max_roll_deg 0.5
set flow_vel_max_pitch_deg 0.5
set flow_hold_enable 1
set blackbox_mode NORMAL
set debug_mode FLOW_PITCH
save
reboot
```

This changes only the new velocity gains/limits/mode plus master enable; it does
not overwrite the saved DIRECT gains. Physical calibration coefficients must
already be saved. Retain the verified swap=0/invertX=0/invertY=1 mapping. Fresh
boot needs a new stationary zero calibration. Verify persistence and readiness
on the bench before the final boot; exiting CLI reboots, so keep stationary for
that final startup too. Existing CLI arming inhibition is unchanged.

Use a clear controlled test area and a brief low hover within the validated
height range, with immediate manual takeover/disarm available. The first flight
is for direction, stability and useful logs, not tight hold. With ki=0 it begins
as proportional velocity feedback; enable small integral (e.g. 0.02 deg/m with
0.1-degree I limit) only in a later test after reviewing stable logs.

Abort the test for a new/growing pitch or roll oscillation, accelerating drift,
correction toward the drift rather than against it, unexpected tilt/throttle
behavior, loss of receiver/sensor validity, or any inability to maintain control.
Disarm immediately if there is runaway motion, an imminent collision or a tip-over;
otherwise take over, land and disarm safely rather than dropping from height.
Do not retune inner PIDs to hide a FLOW/rotation/height/sign problem. Loss of useful
logging also ends this diagnostic test: land and fix logging before repeating.

Use FLOW_PITCH to locate raw/rotation/velocity/correction/attitude/rate/PID/motor
onset. Use a separate FLOW_PI or FLOW_HEIGHT run only if the first trace warrants
it. Motor command logs cannot prove a mechanical defect or actual motor speed.

## 9. Cost, validation and modified files

No new task, sensor I/O, high-rate String operation, heap sample buffer or blocking
flight-loop serial print was introduced. Extra work is bounded: gyro integration
per existing IMU update, velocity/filter per FLOW frame, PI integration per new
FLOW sequence, eight debug conversions per log sample and <=64-byte UART drain
per Blackbox visit. The rotation capture reserves 256 fixed 120-byte snapshots (30 KiB); UART buffering reserves 4 KB. At 125 Hz the eight debug channels add at
most roughly 2 KB/s of uncompressed 16-bit values (typically less with Blackbox
prediction); total log bandwidth includes all standard fields and headers.
Dropped bytes and normal loop-rate/status measurements must be checked on the
actual aircraft. No on-device CPU timing, physical calibration or flight testing
was performed by this implementation.

Created:
- lib/Espfc/src/Control/FlowVelocity.h
- lib/Espfc/src/FlowRotationCapture.h
- lib/Espfc/src/Blackbox/FlowLog.h
- lib/Espfc/src/Utils/BufferedTx.h
- test/test_flow_velocity/test_flow_velocity.cpp
- tools/capture_blackbox.py
- docs/FLOW-VELOCITY-HOLD.md (this guide)

Modified:
- Control/FlowHold.h: selectable PI, telemetry, unchanged DIRECT branch.
- MotionEstimator.h: reused sampling/timing, gyro integration, body velocity,
  corrected provisional world signs, calibration status accessors.
- SerialManager.cpp: settings synchronization and coherent velocity publication.
- Controller.cpp: same-task telemetry snapshot for Blackbox; injection unchanged.
- Model.h / ModelConfig.h / Storage.h: v3 append, load/save/migration and mailboxes.
- Cli.h: validated settings, diagnostics, capture and log status.
- Blackbox/Blackbox.h/.cpp and BlackboxSerialBuffer.h: explicit debug selection
  and bounded hardware-UART drain.
- lib/betaflight/src/platform.h: appended debug enum values only, no wire changes.
- test/test_flow_hold/test_flow_hold.cpp: expected v3 version assertions.
- test/test_motion_estimator/test_motion_estimator.cpp: verified sign assertions.
- test/imu.ini: new focused suite.
- Existing FLOW overview/persistence/startup documents: links/version notes.

No target pin defaults, mixer source, motor mapping, receiver implementation or
inner PID source/tuning was changed for this task. Earlier unrelated workspace
modifications were retained.

## 10. Final verification results

- `pio test -c test/imu.ini -e native`: **164/164 passed**, eight suites.
  Includes all 57 FLOW HOLD tests (startup, DIRECT, capture and persistence),
  21 new velocity/rotation/PI/logging cases, existing estimator/UART, sensor and
  IR regressions. Real Controller/Pid sources are included by the focused harness.
- `pio run -e esp32s3`: **SUCCESS**, exact existing target unchanged.
  Flash **980829 / 6553600 bytes (15.0%)**; static RAM
  **129960 / 327680 bytes (39.7%)**. Relative to the preceding IR build:
  +14112 flash bytes and +36656 static RAM bytes.
- ELF debug-type inspection confirms ModelConfig=1232, FlowVelocitySettings=84,
  FlowVelocitySample=120 bytes on ESP32-S3, and matching C/C++ debug IDs 63..67.
- `pio test -e native -f test_fc`: attempted; after correcting the new host UART
  guard, it remains blocked by the pre-existing Windows ArduinoFake Print
  overload ambiguity for size_t/unsigned long long in unrelated CLI methods.
  Those tests and unrelated Print code were not altered. This is not an all-
  generic-native-suite pass.
- Host recorder `--help` smoke check passed. No serial device was opened.
- `git diff --check` passed (existing CRLF conversion warnings only).
- Logs: `.pio/flow-velocity-regression.log`, `.pio/flow-velocity-build.log`,
  `.pio/flow-velocity-full-fc.log`. Firmware artifact:
  `.pio/build/esp32s3/firmware.bin`.

No firmware was flashed. No physical scale, rotational sign/matrix, transport
latency, loop-rate guarantee, bench response or flight stability is claimed
verified by synthetic tests. Those remain the explicit measurement steps above.
