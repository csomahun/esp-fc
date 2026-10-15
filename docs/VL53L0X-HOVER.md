# VL53L0X-assisted hover, first implementation

This adds an opt-in ToF sensor and altitude controller to `pwm_change`. DIRECT
FlowHold, the existing attitude/rate PID, mixer, motor order, PWM configuration
and endpoints are retained. Nothing is uploaded or activated on an aircraft.
Firmware tests do not establish that this aircraft can hover safely.

## Architecture and hardware

The ESP32-S3 target uses **EspWire software I2C** (`ESPFC_I2C_0_SOFT`).
`Hardware::initBus` creates the existing bus using the saved
`pin_i2c_sda`, `pin_i2c_scl` and `i2c_speed` settings; ToF shares that object.
There is no second `Wire.begin`, sensor task, IMU read or fusion implementation.
Target defaults are SDA9/SCL10. Earlier aircraft CLI captures showed SDA18/SCL17;
those saved settings take precedence. `get pin` and `tof_status` show what the
installed firmware actually uses. Do not move wires based on the defaults.

Connect the already-tested downward-facing VL53L0X module to this same SDA/SCL,
common ground, and the supply appropriate to that particular breakout. Keep I2C
logic compatible with the ESP32's 3.3 V pins. Bare sensor and regulated breakout
power requirements differ. Keep the optical window clear.

| Device in this project | I2C address |
|---|---|
| VL53L0X | 0x29 |
| L3G4200D | 0x68/0x69 |
| LSM303DLHC accelerometer | 0x19 |
| HMC5883L / LSM303 magnetometer | 0x1e |
| BMP085/BMP180 | 0x77 |

There is no address collision among these devices. This is a source/configuration
audit, not an electrical scan of the aircraft.

`Device/TofDevice.h` uses the MIT-licensed
[Pololu VL53L0X library, pinned to 1.3.1](https://github.com/pololu/vl53l0x-arduino/tree/1.3.1)
for initialization, SPAD setup and reference calibration. Its low-level access is
adapted to `BusDevice`; license and upstream files are included under
`lib/Espfc/src/Device/VL53L0X`. The blocking range-reading APIs are **not called**.
Initialization happens before the running sensor loop, only when enabled at boot,
with a 100 ms wait limit per initialization wait and sticky bus-error rejection.

Continuous measurement uses a 33,000 us measurement budget and 40 ms programmed
period. Actual delivered rate is reported, not assumed to be exactly 25 Hz.
`SensorManager` services ToF after the gyro and scheduled accel/mag/baro work.
Each service performs at most one bus operation:

1. Poll interrupt-ready register 0x13, no more often than every 5 ms.
2. Read the 12-byte result block at 0x14 on a later service.
3. Clear the interrupt at 0x0b on another service, then publish the sample.

There is no wait-for-ready loop during operation. For address0x29 only, the
software bus gets a **2,000 us transaction budget**, restored to the original
unbounded-by-this-budget behavior after the operation. Clock-stretch waits check
this budget. Stop/cleanup and task preemption can add wall time beyond the budget;
it is not a hard real-time scheduling guarantee. Other devices retain their clock
and stretch settings. The hardware-Wire alternative uses its 2 ms timeout and
restores the previous timeout. A ToF bus failure latches the device offline until
reboot, preventing repeated bus-timeout stalls. Missing measurements expire after
150 ms; a later measurement can recover from a measurement timeout.

Disabling ToF stops polling and invalidates its data. Re-enabling an initialized
device discards the result latched while disabled before accepting a new one.
If it was disabled at boot, enabling requires save/reboot for initialization.

## Validation and height/velocity estimates

Only device range status11 (`RANGECOMPLETE`) is accepted. This is the device
status extracted from bits3..6 of the result byte, **not** the ST PAL `RangeStatus`
number. The reduced driver does not implement all PAL sigma/DMax calculations;
it must not be interpreted as equivalent to the full ST quality assessment.
See [ST API device definitions](https://github.com/zephyrproject-rtos/hal_st/blob/master/sensor/vl53l0x/api/core/inc/vl53l0x_device.h).

Acceptance also requires initialization, finite fresh IMU attitude, configured
range and tilt bounds. IMU age must be below50 ms. ToF age must be below150 ms.
The defaults 0.05–1.5 m are software acceptance bounds, **not a verified range
guarantee** over this carpet or in sunlight.

For a sensor aligned with the downward body axis:

```
distance_m = distance_mm / 1000
vertical_height = distance_m * cos(roll_rad) * cos(pitch_rad)
alpha(hz, dt) = dt / (dt + 1/(2*pi*hz))
filtered_height += alpha(tof_lpf_hz, dt) * (vertical_height - filtered_height)
velocity_raw = (filtered_height - previous_filtered_height) / dt
vertical_velocity += alpha(tof_velocity_lpf_hz, dt) * (velocity_raw - vertical_velocity)
```

Positive vertical velocity means increasing ground clearance. Both slant and
vertical heights must pass the range bounds. Each attitude axis must remain
inside the configured tilt limit. The cosine projection is even in roll/pitch,
so changing an attitude sign does not change this projection. It assumes a flat
floor and correct sensor mounting; obstacles/slope can imitate vertical motion.
Attitude is taken at result receipt, not synchronized to the center of the laser
integration interval. No ToF-to-camera mounting-height offset is calibrated here.

The derivative uses only filtered height, with10 ms <= dt <150 ms. First samples,
invalid data and gaps reset priming; a new first sample has valid height but
invalid velocity. Invalid readings clear eligibility immediately, rather than
holding the last control correction. Historical numeric values can remain in
diagnostics; always consult validity flags.

## New persistent settings

EEPROM schema12 uses a64-byte `HoverSettings` block after the unchanged
schema10 prefix. Schema11 retains its original56-byte prefix; the two new
fields append8 bytes and migrate with defaults0.12 m/300 ms. Payload1288 ->1352 bytes on ESP32-S3, plus4-byte header, within
the existing2048-byte reservation. Exact previous version layouts still load.
Old configurations receive ToF OFF, AltHold OFF, zero altitude gains and AUTO.
Corrupt new settings reset this new block safely. Runtime state is not saved.

| CLI setting | Default | Accepted range / meaning |
|---|---:|---|
| `tof_enable` | 0 | 0/1; initialization requires enabled at boot |
| `alt_hold_enable` | 0 | 0/1 |
| `flow_height_source` | 0 | AUTO=0, TOF=1, BARO_IMU=2, OVERRIDE=3; names accepted by `set` |
| `tof_min_height_m` | 0.05 | 0.02..1 |
| `tof_max_height_m` | 1.5 | min+0.01..2 |
| `tof_max_tilt_deg` | 20 | 1..45 per axis |
| `tof_lpf_hz` | 5 | 0.1..20 |
| `tof_velocity_lpf_hz` | 3 | 0.1..20 |
| `alt_hold_kp_height` | 0 | 0..5, 1/s |
| `alt_hold_kp_velocity` | 0 | 0..2, normalized throttle / (m/s) |
| `alt_hold_ki_velocity` | 0 | 0..2, normalized throttle / m |
| `alt_hold_max_vertical_speed_mps` | 0.3 | 0.01..1 |
| `alt_hold_max_throttle_correction` | 0.1 | 0..0.3 in existing[-1,+1] throttle coordinates |
| `alt_hold_stick_deadband` | 0.1 | 0.01..0.3 around captured throttle baseline |

| `alt_hold_min_activation_height_m` | 0.12 | 0.02..2; activation requires height strictly above this |
| `alt_hold_recapture_ms` | 300 | integer0..5000; stable-stick window after override |

All are disarmed-only CLI changes. NaN, infinity, fractional enable/source values
and out-of-range values are rejected. Existing `flow_hold_enable`, DIRECT/PI mode,
scales, rotational coefficients and gains keep their existing names/defaults.
No new duplicate `flow_use_tof_height` switch is needed.

## Altitude control and pilot behavior

The first implementation uses **capture-and-override**, not commanded climb speed.
It operates only when armed, ANGLE active, RX valid, no failsafe, current IMU valid
and within tilt limit, fresh coherent sensor heartbeat, ToF height and derivative
valid, gains configured, and filtered height strictly above `alt_hold_min_activation_height_m`.
Throttle need not be near zero; it must be finite and in[-1,+1].
AIRMODE alone is insufficient. Gimbal/robot mode is not an altitude-control path.

On activation: target=current filtered height, throttle_baseline=current pilot
throttle, integral=0, correction=0. Inside the deadband, output is the captured
baseline plus correction, not the changing pilot input plus correction.
Subsequent updates occur once per new ToF sample:

```
height_error = captured_target - filtered_height
desired_vz = clamp(kp_height * height_error, -max_speed, +max_speed)
velocity_error = desired_vz - measured_vz
P = kp_velocity * velocity_error
I_candidate = clamp(I + ki_velocity * velocity_error * measured_dt, -limit, +limit)
```

Integration is accepted only when it does not push further into correction/output
saturation. P+I is bounded by the configured correction and the available[-1,+1]
throttle space. The result is added at `Controller::outerLoop`'s existing thrust
setpoint, carried through `innerLoop`, then the unchanged mixer/driver path.
The original throttle is returned exactly when disabled/ineligible.

A0.1 correction is5% of the full normalized span, **not100 PWM microseconds**.
The actual motor change also depends on the unchanged mixer and endpoints.
This PI cannot observe true thrust or guarantee motor headroom; anti-windup is
at the altitude correction/output boundary, not motor saturation feedback.

Outside the deadband around that baseline, correction and integral clear
immediately and manual throttle passes through. Pilot override remains pending
until throttle stays within the deadband of a fixed stability-window anchor for
`alt_hold_recapture_ms`. Exceeding that anchor band restarts the window; small
per-loop ramp steps cannot evade it. This is a tolerance-based stable window,
not a zero-derivative requirement. Afterward both current height and current
pilot throttle are captured; the old altitude target is not resumed.
Safety-gate failures cancel pending recapture and invalidate the baseline.
Disarm, failsafe, stale/invalid ToF, stale IMU/heartbeat, excessive tilt and ANGLE
exit also clear correction. There is no retained stale throttle command, hover
throttle learning, automatic takeoff/landing or autonomous altitude recovery.

## FLOW height selection and existing horizontal control

| Selection | Behavior |
|---|---|
| AUTO | Preserve a positive legacy explicit override first; otherwise valid enabled ToF, then existing baro/IMU estimator |
| TOF | Require fresh enabled ToF; no barometer or override fallback |
| BARO_IMU | Use the existing height estimator, including its documented barometer fallback; ignore manual override |
| OVERRIDE | Require positive existing `flow_height_override_m`; no automatic sensor fallback |

Actual source codes:0 INVALID,1 OVERRIDE,2 FUSED_BARO_IMU,3 FILTERED_BARO_FALLBACK,
4 TOF. CLI reports the selected source. Source transitions invalidate the old
velocity and reset its filter priming. Required ToF loss invalidates velocity even
when barometer data is good. The existing airborne height/dwell gate uses ToF
height when selected; its thresholds are retained. Its snapshot heartbeat is
current but underlying ToF validity is still bounded by the original sample age.
Legacy HEIGHT_ESTIMATOR debug68 retains its barometer telemetry/source packing;
use TOF_ALT_HOLD72 for ToF and FLOW_HEIGHT66/FLOW velocity CLI for selected height.
The existing FLOW frame height timeout can be stricter than the ToF150 ms timeout.

DIRECT never uses ToF/height to compute its Roll/Pitch offsets. Its gains,
filters, axis mapping and rejection gates remain unchanged. VELOCITY_PI reuses
`MotionEstimator::predict/onFlow`, existing integrated gyro coverage checks,
`FlowVelocityPi` and the actual ANGLE injection point; no parallel controller is
introduced. Existing calibration, failsafe, pilot override, timing,20-degree
attitude and yaw-rate guards continue to apply.

The UART parser supplies signed X/Y **per received frame**. The estimator's
physical model treats these as integrated image-displacement counts. The parser
does not establish a manufacturer's physical counts-to-radians specification;
that model must pass the translation/rotation calibration tests on this module.
Host arrival timing is accepted only for isolated promptly drained frames;
buffered batches cannot recover per-frame timing and are rejected.

```
cX = rawX - biasX; cY = rawY - biasY
rX = rotXRoll * integrated_gyro_roll + rotXPitch * integrated_gyro_pitch
rY = rotYRoll * integrated_gyro_roll + rotYPitch * integrated_gyro_pitch
tX = cX - rX; tY = cY - rY
sx = (invertX ? -tX : tX) * scaleX
sy = (invertY ? -tY : tY) * scaleY
velocity_right   = -(swapXY ? sy : sx) * height / frame_dt
velocity_forward = -(swapXY ? sx : sy) * height / frame_dt
```

Scale units are positive radians/count; rotational coefficients are signed
counts/radian in the **raw sensor axes before inversion/swap**. The existing
sign convention for swap0/invertX0/invertY1 makes raw-X-negative motion rightward
and raw-Y-positive motion forward. Actual mounting must be verified, not inferred
from the math. Zero scales remain invalid; no arbitrary physical calibration is
installed. Rotation compensation must be explicitly enabled and its matrix
calibrated; enabled with missing coefficients rejects velocity.

Existing horizontal PI uses zero velocity targets, error=-velocity, separate
X/Y P/I, conditional integration, integral limits and bounded correction angles
in degrees. Positive rightward velocity requests negative roll; positive forward
velocity requests negative pitch in this project's convention. Pilot roll/pitch
outside the existing stick deadband disables/resets the corresponding axis.
Altitude and horizontal controllers have separate targets/integrators: horizontal
offsets never write the altitude target and altitude correction never writes
roll/pitch setpoints.

## CLI and Blackbox

New read-only, disarmed commands:

```
tof_status
alt_hold_status
hover_timing_status
```

`tof_status` reports pins/bus speed/errors, enable/presence/initialization, slant,
vertical and filtered height, sample status/age/rate, velocity/validity, attitude,
projection factor, invalid/timeout counts and transaction durations.
`alt_hold_status` reports target, measured height/velocity, errors, target velocity,
P/I, correction/limit, active/eligible/override and rejection reason. It also
reports throttle_input, throttle_baseline, throttle_delta, stick_deadband,
baseline_valid, recapture_pending and recapture_elapsed_ms. These use the same
controller snapshot. All eight debug channels remain assigned as before;
TOF_ALT_HOLD72 and debug[7] bit definitions are unchanged.
`hover_timing_status` measures gyro-read attempt, successful gyro-read and actual
Controller::update intervals, min/max/average/count and I2C errors. A successful
driver read is not a hardware-timestamped IMU conversion. CLI output itself can
perturb timing; compare long quiet windows and counter deltas.

`flow_hold_status` retains the existing coherent controller snapshot, velocity
rotation/translation/scale/PI diagnostics and adds ToF diagnostics. The appended
ToF status is the current sensor-task view, not necessarily the identical instant
as the earlier controller snapshot. Both timestamps/ages remain available.
Existing `flow_velocity_status`, `flow_velocity_debug`, `flow_velocity_preview`,
`flow_rot_capture` and `flow_translation_capture/analyze` support calibration.

New **TOF_ALT_HOLD=72**, appended after MOTOR_OUTPUT71. MOTOR_ALLOCATION69 and
FLOW_HOLD70 are unchanged. Snapshot is encoded in the controller task, then copied
by Blackbox without rerunning control/filter calculations.

| Field | Meaning | Units/scaling |
|---|---|---|
| debug[0] | raw slant distance | mm |
| debug[1] | filtered vertical height | mm |
| debug[2] | vertical velocity | mm/s, positive up |
| debug[3] | captured altitude target | mm |
| debug[4] | applied altitude correction | normalized throttle x1000 |
| debug[5] | altitude velocity P | normalized throttle x1000 |
| debug[6] | altitude velocity I | normalized throttle x1000 |
| debug[7] | flags and ToF error | below |

All conversions saturate to signed16-bit and map nonfinite values to0.
Flags: bit0 ToF enabled;1 initialized;2 fresh valid height;3 velocity valid;
4 AltHold enabled;5 eligible;6 active;7 pilot override. Bits8..11 contain ToF
error:0 none,1 disabled,2 not initialized,3 bus,4 measurement timeout,5 range
status,6 range bounds,7 IMU,8 tilt,9 stale. Velocity data require bits2 **and**3.
Altitude target may be historical while inactive; check bit6.

FLOW_HOLD70 layout2 remains:0/1 filtered lateral/longitudinal m/s x1000 in PI
(DIRECT retains its own units),2/3 applied Roll/Pitch degrees x1000,4 FLOW age ms,
5 eligibility,6 estimator/calibration flags,7 limits/reasons. See
[FLOW-HOLD-V2.md](FLOW-HOLD-V2.md) for unchanged bit definitions.

## Test stages and exact starting commands

First install the reviewed build yourself. Keep propellers removed for A/B/D.
Start A with all control additions off; this work does not fix existing damaged
props, thrust imbalance or basic attitude instability.

### A — ToF only, and timing comparison

Before enabling ToF, let the board run quietly for30–60 seconds and record:

```
build_info
get pin
hover_timing_status
```

Then:

```
set tof_enable 1
set alt_hold_enable 0
set flow_hold_enable 0
set flow_height_source TOF
save
reboot
```

`save` persists settings; this fork requires the separate `reboot` command. After reconnecting:

```
build_info
tof_status
alt_hold_status
hover_timing_status
```

Keep the sensor downward over a flat surface, test approximately0.2/0.5/1.0 m,
then move it slowly up/down. Height should increase upward, velocity should be
positive upward and return near zero when stationary. Tilt without translating
and inspect raw versus corrected height. Move outside the configured range and
confirm invalid status. Send full status output with measured reference distances,
plus two timing snapshots30 seconds apart, with ToF OFF and ON on separate boots.
Do not proceed if gyro/control timing or I2C errors worsen materially.

### B — ToF logging

```
set debug_mode TOF_ALT_HOLD
save
reboot
```

Record manual vertical motion using the existing Blackbox recording setup with
props removed. If recording requires arming, use the normal explicit transmitter
arming procedure; the firmware does not auto-arm. Do not bypass arming checks.
Send original BBL, CSV, reference movement distances and the CLI settings.

### C — Altitude only

Only after A/B and stable basic ANGLE control pass. Keep `flow_hold_enable 0`.
Altitude gains default0 deliberately: setting `alt_hold_enable 1` alone must
report `gains_unconfigured` when otherwise eligible. Choose tested gains from
measured response, not an assumed generic hover throttle. Verify negative height
error produces negative correction and positive error positive correction on a
suitable protected test setup before a short flight. Hold the activation throttle approximately steady; moving farther than the
captured-baseline deadband immediately returns to manual throttle, then stable
stick recaptures a new target after the debounce.
Use TOF_ALT_HOLD logging and examine target, velocity, P/I and correction limits.

### D — Velocity estimator only

```
set alt_hold_enable 0
set flow_hold_enable 0
set flow_hold_control_mode VELOCITY_PI
set flow_height_source TOF
save
reboot
```

Remain stationary through boot zero calibration; verify `flow_calibration_status`.
Use `flow_velocity_status`, `flow_rot_capture 5` and the existing rotation capture
output while rotating about roll/pitch with minimal translation. Fit the signed
counts/radian matrix to integrated gyro motion. Set the measured
`flow_rot_x_roll`, `flow_rot_x_pitch`, `flow_rot_y_roll`, `flow_rot_y_pitch`, then
`flow_rot_comp_enable 1`. Pure rotation should leave approximately zero
translation. Do not copy synthetic unit-test coefficients into the aircraft.

Calibrate scales using known horizontal displacement at measured constant height:
for a raw axis, scale magnitude approximately displacement / (height * summed
translation counts), subject to the documented axis/sign mapping. Test both axes,
both directions, and different speeds/heights. Existing
`flow_translation_capture 5` and `flow_translation_analyze X <signed_m>` (or Y)
produce proposals after usable scales/data exist; they never install values.
Keep gains and `flow_hold_enable` zero until correct signs and units are verified.

### E — Horizontal VELOCITY_PI only

Keep `alt_hold_enable 0`. With validated scales, rotation matrix and height,
select ANGLE, then explicitly enable FLOW and use conservatively validated X/Y
PI gains and correction limits. Log FLOW_HOLD. Check its active bits and applied
offsets, not only the enable setting. Verify existing airborne dwell/height gates.
This holds velocity, not an absolute XY location, and still needs pilot takeoff.

### F — Combined

Only after independent C and E pass, enable both controllers. Record separate
TOF_ALT_HOLD and FLOW_HOLD runs; one eight-field debug mode cannot hold all raw
signals simultaneously. Check that pilot override, invalid height and disarm
clear the appropriate corrections. No PID/mixer/motor settings are prescribed.

## Files, tests and remaining hardware verification

New implementation: `Control/Hover.h`, `HoverHeight.h`, `HoverDiagnostics.h`,
`Device/TofDevice.h`, vendored `Device/VL53L0X/`.
Integration: `Hardware.h`, `SensorManager.h/.cpp`, `Controller.h/.cpp`, `Model.h`,
`ModelConfig.h`, `Storage.h`, `SerialManager.cpp`, `MotionEstimator.h`,
`Control/FlowVelocity.h`, `Control/FlowHold.h`, `Cli.h`, `Blackbox/Blackbox.cpp`, Betaflight `platform.h`.
Bus deadline adapter: `Device/BusI2C.cpp`, EspWire `EspWire.h/.cpp`, `esp_twi.h/.cpp`.
Tests: `test_flow_hold/hover_tests.h`, its runner, `test_flow_velocity`,
schema expectations in `test_height_estimator`/`test_rc_deadband`, and
`test/all_native_sources.py` for the actual driver dependency.

Tests cover range/status/tilt/IMU, freshness and wraparound, filtering/velocity
sign, target capture, positive/negative correction, limiting/anti-windup,
disarm/failsafe/override/disabled identity, settings validation/migration,
debug encoding, all16 enable/mode combinations through the actual Controller,
one-bus-operation polling, timeout, offline latch and re-enable result discard.
ToF source scaling/loss/change is tested through the real MotionEstimator.
Existing rotation/mapping/scale-zero/PI, DIRECT, auto-zero, save, Blackbox and
mixer regressions run in the full suite.

Initial implementation verification (2026-10-13, before the baseline correction):

| Check | Result |
|---|---|
| Complete native suite | **362/362 PASS**, including347 existing tests and15 new test groups |
| ESP32-S3 build | **SUCCESS** |
| Static RAM | 213584 /327680 bytes |
| Flash | 1049877 /6553600 bytes |
| Actual Xtensa `Cli::execute` frame | 1312 bytes;1536-byte regression budget passes |
| `git diff --check` | passes (existing line-ending warnings only) |
| Hardware upload / motor activation | none |

Commands used: `pio test -c test/all_native.ini -e native` and
`pio run -e esp32s3`, plus `tools/check_cli_stack.py` against the final ELF.
Logs: `.pio/hover-tests.log`, `.pio/hover-build.log`.
ELF SHA256: `BA13DB11DF7943F7294773F13DDF39728E17DFCC6A44977797FACEAEE43DCD49`.

The tests exercise the real poll state machine against a fake I2C device; they do
not simulate physical SCL/SDA clock stretching or prove the2 ms target deadline
on hardware. The stack check is the dispatcher's own frame, not a proof of total
task stack usage. Real ToF accuracy, coverage over the chosen floor, CPU/I2C timing impact,
mounting signs and closed-loop flight behavior remain hardware measurements.

## Captured-throttle activation correction (2026-10-13)

The previous `abs(throttle)>deadband` gate incorrectly rejected noncentral hover
throttle. Debug flags159 mean bits0/1/2/3/4/7 set: ToF enabled/initialized,
height/velocity valid, AltHold enabled, pilot override; eligible/active unset.
The new gate captures real pilot throttle at any valid normalized value.
`Input::setInput` maps filtered input from configured channel min/max to[-1,+1].
With1000..2000 input endpoints:0.25=1625 us,0.75=1875 us, and deadband0.1=50 us.
These are receiver-command units, not motor PWM. A viewer's throttle percent
must not be compared directly with this normalized coordinate.

After installing this build yourself, with propellers removed:

```
build_info
set alt_hold_enable 0
set alt_hold_min_activation_height_m 0.12
set alt_hold_recapture_ms 300
set alt_hold_stick_deadband 0.1
set debug_mode TOF_ALT_HOLD
save
reboot
tof_status
alt_hold_status
get alt_hold_
```

First verify valid height/velocity above0.12 m and the two settings after reboot.
Existing gains are preserved; zero gains continue to block activation. After
sensor tests pass and gains have been chosen from measured response, enable with
`set alt_hold_enable 1`, `save`, `reboot`. Use normal ANGLE/arming on the protected
props-off setup and existing Blackbox recording. CLI diagnostics are disarmed-only:
do not expect `alt_hold_status` after disarm to retain an active baseline.
Test steady noncentral throttle, then movement beyond the deadband and a stable
hold for300 ms; inspect active/override bits in BBL. This verifies activation,
not real loaded altitude response. Send BBL/CSV and disarmed status/settings.
Do not bypass arming checks or change motor/PID settings for this test.

Changed for this correction: Control/Hover.h, Control/HoverDiagnostics.h, Cli.h,
Storage.h, test_flow_hold/hover_tests.h and its runner, schema expectations in
 test_height_estimator and test_rc_deadband, and this document. No rate PID,
DIRECT FlowHold, mixer or motor endpoints were edited for this correction.
Schema12 preserves the schema11 prefix and defaults only the appended fields.
The complete native suite passes364/364, including new debounce/wraparound and
baseline-headroom groups plus expanded activation, override, migration and
safety cases. Logs: `.pio/alt-baseline-tests.log`, `.pio/alt-baseline-build.log`.
`ESP32-S3 SUCCESS`: RAM213704/327680, flash1050945/6553600 bytes. CLI dispatcher frame1344/1536 bytes passes. `git diff --check` passes. No upload or motor activation performed.
