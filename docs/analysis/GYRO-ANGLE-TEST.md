# Known-angle gyro diagnostic - 2026-10-15

The existing `flow_time_trace` ring and FLOWROT capture depend on FLOW intervals
and bounded optical capture gates. `flow_velocity_debug` reports a single interval;
attitude/Euler output is not an independent accumulated gyro measurement. No
suitable manually bounded FLOW-independent gyro-angle command existed.

New read-only command family:

```
gyro_angle_test start
gyro_angle_test status
gyro_angle_test stop
```

Start resets only a dedicated fixed-size diagnostic object owned by Cli. It refuses
while already active, armed/ARM-requested or gyro calibration is not IDLE. It prints
only a short acknowledgement. Status reports current accumulated values; stop
freezes before printing. Later status queries preserve that frozen result.
No settings, gyro calibration, estimator state or controller outputs are written.
No FLOW packets, height, matrix or translation scale are needed.

## Integration path and quality

`GyroSensor::read/filter` produces aligned, bias-calibrated, filtered
`_model.state.gyro` in rad/s. `SensorManager::publishMotionImu` copies this to
`ImuSample::gyro`, alongside `gyroTimestampUs=micros()` and its validity flag.
`SerialManager::update` gives the same mailbox snapshot to MotionEstimator and
the new observer. Distinct accel-derived sequence values select observations,
matching the existing FLOW gyro-history consumption. This is not a high-rate FIFO
or a gyro conversion-time timestamp. The observer requires a valid mailbox
snapshot, including its existing IMU-valid flag; it does not alter those flags.

For each accepted pair of observations t_previous, t_current:

```
dt_seconds = uint32(t_current - t_previous) * 1e-6
angle_roll  += previous_gyro.x * dt_seconds
angle_pitch += previous_gyro.y * dt_seconds
angle_yaw   += previous_gyro.z * dt_seconds
```

Causal zero-order hold matches the FLOW history's integration convention, but no
FLOW timestamps are used. All three sums are double precision. Samples before
start are ignored. First accepted sample establishes the boundary; stop does not
extrapolate the last rate to the command timestamp. Thus `leading_us` and
`trailing_us` explicitly report uncovered endpoints. Move only after startup and
remain stationary before stopping so these small omitted intervals contain no
intended movement. Body-axis rate integrals are not arbitrary-motion Euler angle
changes: the physical test must isolate one rotation axis.

Output includes active, quality, first failure reason, elapsed_us,
integrated_roll_rad, integrated_pitch_rad, integrated_yaw_rad, samples,
invalid_count, gap_count, max_sample_gap_us, covered_us, leading_us and trailing_us.
`quality=VALID` means >=2 samples with no detected failure, not validated physical
scale. Require active=0 on the final result. Maximum gap includes a detected
observation-service timeout when no next sample exists, not just accepted gaps.

Duplicate sequence observations are not integrated twice. Nonfinite/invalid,
missing gyro clock, stale/future or nonmonotonic timestamps invalidate and freeze.
A gap >10 ms, including waiting for the first sample, invalidates and freezes
without integrating the unknown interval. ARM request, arming or active gyro
calibration aborts similarly. A 60-second bound prevents indefinite captures.
First failure remains frozen. Unsigned differences support micros wrap for these
short captures. Do not issue status or other verbose commands during movement:
printing may perturb serial observation cadence. Any INVALID result is unsuitable
for a physical scale decision; never extrapolate through its missing data.

## L3G4200D range audit

`Device/GyroL3g4200d.h::begin` writes CTRL_REG4 (0x23) = **0xA0**:
BDU=1, BLE=0, FS1:FS0=10, self-test off. ST's L3G4200D datasheet Doc ID17116 Rev3,
section7.5/Table31, maps FS=10 to **+/-2000 dps**. Table4 lists sensitivity
**70 mdps/digit = 0.070 dps/LSB** at that range. The driver's `getGyroScale()`
returns **0.070f**, and `GyroSensor::begin` converts it once with `Math::toRad`.
Range and code sensitivity therefore match. No range/filter/sensitivity change
was made. Initialization checks write success but does not read back CTRL_REG4;
this audit proves intended source configuration, not the register value currently
on the aircraft. Datasheet source: [ST L3G4200D datasheet, distributor-hosted copy](https://www.mouser.com/datasheet/2/389/l3g4200d-954834.pdf).

## Four short physical tests

Props removed, disarmed, ARM switch off; FLOW control stays disabled. Allow existing
gyro startup calibration to finish while stationary. Do not change range, filters,
FLOW coefficients, timing, gains or translation scales. Do not save settings.
The new firmware was built only; installing it requires a separate explicit upload
request. Record `build_info` before the tests, not during capture.

Use a square, angle jig, mechanically marked 0/90-degree positions or external
inclinometer. Mark level and each required endpoint. Establish positive body Roll
and Pitch directions from the configured board/gyro alignment and right-hand
axis convention independently of the integral result. A reversed configured
axis must not be disguised by relabelling the trial afterward.

For EACH trial, separately:

1. Place the aircraft at the physically marked level (zero) position. Hold still
   about one second. Start a saved terminal log and label the intended axis/sign.
2. Run `gyro_angle_test start`; wait about 0.5 seconds stationary after its short
   acknowledgement. Do not issue further commands during motion.
3. Rotate smoothly in roughly 2-4 seconds about ONLY the specified body axis to
   its externally marked endpoint. No need for abrupt motion or optical texture.
4. Hold at the endpoint about 0.5 seconds to include the filtered rate's settling.
5. Run `gyro_angle_test stop`. Save the entire GYROANGLE line. Require active=0,
   quality=VALID, invalid_count=0 and gap_count=0. Check off-axis integrals too.
6. If desired, `gyro_angle_test status` rereads the frozen result. Return to level
   only AFTER stopping, outside the measurement interval.

| Trial | Endpoint from level | Read field | Expected signed radians |
|---|---|---|---:|
| Roll +90 | +90 degrees Roll | integrated_roll_rad | +1.5707963268 |
| Roll -90 | -90 degrees Roll | integrated_roll_rad | -1.5707963268 |
| Pitch +90 | +90 degrees Pitch | integrated_pitch_rad | +1.5707963268 |
| Pitch -90 | -90 degrees Pitch | integrated_pitch_rad | -1.5707963268 |

Each start resets the preceding result; save it first. Do not rotate +90 and then
back to zero inside one capture, which would cancel the signed integral.

## Interpretation (no automatic rescaling)

For each trial record signed `scale_ratio = measured_rad / 1.5707963268` and the
sign. Negative-direction trials should have scale_ratio near -1. Apply magnitude
bands to `abs(scale_ratio)`, while separately checking the expected sign:

- 0.95..1.05: physical scale likely correct for this check.
- 0.90..1.10 outside that narrower band: marginal; investigate reference precision,
  residual gyro bias, axis purity and settling error.
- Outside 0.90..1.10, wrong sign, or inconsistent directions: investigate gyro
  configuration/scale/alignment before continuing FLOW work.

Compare absolute magnitudes in both directions and both axes. An invalid capture
has no scale verdict. These are engineering screening bands, not datasheet accuracy
certification. No real hardware angle results are available yet. A single result
never triggers automatic firmware rescaling. Even four good results do not validate
the FLOW matrix; they isolate gyro physical scaling as a less likely explanation.

## Files and verification

New `lib/Espfc/src/GyroAngleTest.h`; CLI integration in `Cli.h`, observation hook
in `SerialManager.cpp`; new `test/test_flow_velocity/gyro_angle_tests.h` and runner.
No changes to MotionEstimator, gyro driver/filter, calibration or FLOW coefficients.
Final verification:

| Check | Result |
|---|---|
| Complete native suite | 397/397 PASS |
| New gyro-angle groups | 4/4 PASS |
| ESP32-S3 build | SUCCESS |
| Static RAM | 244840/327680 bytes (+96) |
| Flash | 1097149/6553600 bytes (+1956) |
| Actual Xtensa Cli::execute frame | 912/1536 bytes |
| git diff --check | PASS; existing line-ending warnings |
| Upload / settings save / motor activation | None |

Tests cover constant rates, signed +/-90-degree Roll/Pitch, causal hold, irregular
intervals, duplicate sequences, pre-start timestamps, micros wrap, stale or missing
clock, nonmonotonic timestamps, observation gaps, arming, calibration state,
reset/refused restart, frozen stop and input snapshot immutability. Existing
controller and gyro-driver regressions pass. The dispatcher stack check does not
measure total nested task stack or real hardware scheduling overhead.

Logs: `.pio/gyro-angle-tests.log`, `.pio/gyro-angle-build.log`.
Commands: `pio test -c test/all_native.ini -e native`, `pio run -e esp32s3`,
`python tools/check_cli_stack.py --objdump <Xtensa objdump> --elf .pio/build/esp32s3/firmware.elf`,
`git diff --check`. No hardware angle validation is claimed.
