# BMP180 altitude trace and stationary-height diagnostics

## Findings before changes

There is no stored ground-pressure variable. `ModelState::baroAltitudeBias`
stores an altitude offset in meters; `baroAltitudeBiasSamples` counts how many
startup samples may still modify it. Normal firmware has zero-initialized global
state at boot. `BaroSensor::begin()` sets the count to twice its nominal rate:
64 samples at OSS=3 and an 800 Hz gyro. It does not explicitly reset the bias
value if begin is called again. The normal application calls it at startup via
`Espfc::begin()` -> `SensorManager::begin()`, not on arming.

For each successful pressure sample while the count is positive:

```text
bias += 0.2 * (filtered_absolute_altitude - bias)
relative_altitude = filtered_absolute_altitude - bias
```

This exponentially smooths the startup zero. Its error multiplier is 0.8 per
sample, so its time constant is -1/ln(0.8) = 4.48 samples, or 0.14–0.15 seconds
at 29–32 Hz. The learning window is 64 successful samples (about 2.0–2.2 seconds;
failed reads extend it). Afterward the count stays zero and the bias is fixed.
Neither arm nor disarm rezeros it. No continuous pressure-baseline tracking,
leaky altitude integrator, or altitude fusion exists in this output path.

Moving during startup can shift the zero toward an elevated position. That can
produce apparent height loss. It cannot explain a sustained 1 m -> 0.5 m decay
under constant input after initialization. The constant-height regression tests
pass against the existing calculation, so no baseline/equation/filter change was
made. Actual pressure drift or temperature-compensation changes remain possible;
the hardware observation alone cannot distinguish them.

## Complete path

1. `Device/BusI2C.cpp`, `BusI2C::read`: transfers register bytes through EspWire
   on the configured bus. `Hardware::detectBaro` selects `BaroBMP085`.
2. `Device/BaroBMP085.h`, `readTemperature`: reads two bytes at 0xF6 as UT and
   calculates B5 (`_t_fine`) from the big-endian EEPROM coefficients. B5 is used
   directly in pressure compensation; the separately filtered display temperature
   is NOT used by the compensation equations.
3. `BaroBMP085::readPressure`: reads three bytes at 0xF6..0xF8. OSS=3 gives
   `UP = packed >> 5`. Bosch integer compensation returns pressure in whole Pa,
   represented as float. Transfer/invalid-sample failures return NaN.
4. `SensorManager.cpp`, `read` / `updateDelayed`: calls `BaroSensor::update`
   after higher-priority sensors. `BaroSensor::read` waits asynchronously for
   temperature and pressure deadlines (4.55 ms and 25.55 ms).
5. `Sensor/BaroSensor.h`, `readPressure`: stores compensated, unfiltered Pa in
   `state.baroPressureRaw`, then applies an internal PT1 to get `baroPressure`.
   Its cutoff is nominalRate * 0.1 converted to integer Hz: 3 Hz at nominal 32 Hz.
   This internal pressure PT1 is separate from the user-configured altitude LPF.
6. `Math/Utils.h`, `Math::toAltitude`: computes
   `44330.f * (1.f - pow(pressure / 101325.f, 0.1903f))` in meters.
7. `BaroSensor::updateAltitude`: applies the configured altitude filter
   (`baro_lpf_type BIQUAD`, `baro_lpf_freq 3`) to that absolute altitude, producing
   `baroAltitudeRaw`. Despite its name, this field is already filtered.
   Startup learning updates the bias if permitted, then subtracts it to produce
   `baroAltitude` (relative meters).
8. `Msp/MspProcessor.h`, `MSP_ALTITUDE`: sends
   `lrintf(state.baroAltitude * 100.f)` as four little-endian bytes using
   `MspResponse::writeU32` in `Msp/Msp.h`, followed by zero vario (two bytes).
   The signed altitude is encoded as a 32-bit two's-complement value, even though
   the byte writer takes uint32_t. No smoothing or re-zeroing occurs here.
   `SerialManager.cpp` routes MSP requests/replies to the serial stream.
9. `Blackbox/Blackbox.cpp` records the same relative altitude in centimeters.

All source paths above are under `lib/Espfc/src`. Configurator rendering itself
is outside this checkout and was not tested on the connected board.

## Equation and precision

The pressure ratio is dimensionless: both input pressure and 101325 are Pa.
Lower pressure produces greater positive altitude. Local relative altitude is
the difference of two standard-atmosphere altitudes, not a pressure integral.
All altitude/filter/bias storage is float. There is no integer division in the
altitude equation. Float cancellation near sea level introduces millimeter-scale
quantization, not a delayed half-meter return. BMP compensation intentionally
uses Bosch's integer-Pa algorithm (1 Pa is approximately 0.083 m near sea level).
MSP rounds to centimeters only at serialization. These quantizations do not
cause time-dependent decay for constant input. Equation and units agree with
the [Bosch BMP180 datasheet](https://cdn-shop.adafruit.com/datasheets/BST-BMP180-DS000-09.pdf).

## Hardware diagnostic

Keep BIQUAD 3 Hz and the working sensor settings. Flash this build, keep the
board on the table for at least 10 seconds, and open the CLI:

```text
get baro_
status
baro_debug
```

`baro_debug` is an on-demand diagnostic command, not a saved configuration mode.
Each request returns one line with all fields; repeat it during each hold, or
have a serial terminal send `baro_debug\r\n` every 200 ms (5 Hz). Stop sending
commands to stop output. No reboot or `save` is required to enable/disable it.
Use one serial client at a time; the Configurator GUI cannot simultaneously
plot normal MSP sensors while its port is in CLI mode.

| Field | Meaning |
|---|---|
| ms, active | Snapshot uptime and sensor enabled/present flag |
| up, ut, b5 | Last BMP ADC pressure, ADC temperature, fine temperature coefficient |
| pressure_pa | Compensated, unfiltered pressure |
| filtered_pa | Internal PT1 pressure output |
| temperature_c | Compensated unfiltered temperature (0.1 C resolution) |
| sea_level_pa | Fixed equation reference, always 101325 |
| reference_equiv_pa | Diagnostic inverse of bias_m; not an actual stored reference pressure |
| bias_m, bias_samples | Actual stored altitude baseline and learning samples remaining |
| absolute_m | Altitude after BIQUAD, before bias subtraction |
| relative_m | Relative altitude supplied to MSP |
| msp_cm | Same rounding expression used by MSP_ALTITUDE |

The inverse shown is `101325 * pow(1 - bias/44330, 1/0.1903)`. It is only a useful
representation of the altitude baseline in Pa, not a new pressure reference in
the calculation. Snapshots copy live state and do not trigger I2C reads; on a
dual-core board adjacent fields can straddle a sensor update. Temperature and
pressure ADC samples are necessarily from separate conversions. Invalid reads
leave the last valid state in place; also check the measured baro rate and I2C
errors. The command reports only existing state plus last ADC values.

Repeat table -> 0.5 m -> 1 m -> table, holding each position 30–60 seconds:

- `bias_samples` must be zero throughout; `bias_m` and `reference_equiv_pa`
  should stay fixed. Otherwise baseline learning/reinitialization is involved.
- If `pressure_pa` rises while the 1 m height is fixed and `filtered_pa` follows,
  the change precedes the altitude equation. About +6 Pa explains a 0.5 m loss
  near sea level. Watch UT/B5/temperature to investigate compensation changes;
  correlation alone does not prove a compensation defect.
- If pressure is stable but filtered pressure changes only just after a step,
  that is filter settling. The tests cover long holds after this transient.
- If `relative_m` and `msp_cm/100` agree and drift together, MSP conversion is
  not introducing the drift. If GUI and these snapshots disagree, capture the
  actual MSP replies separately before blaming the sensor path.

## Changes and verification

Only `lib/Espfc/src/Cli.h` (snapshot command),
`lib/Espfc/src/Device/BaroBMP085.h` (last-ADC diagnostic getters),
`test/test_baro_mag/test_baro_mag.cpp` (regressions), and this document changed
for this investigation. No pressure, reference, altitude equation, or filter
behavior was changed.

Tests simulate startup at 101325 Pa, then 0.5 m, 1 m, 0.5 m, zero, -0.5 m, and
zero, holding each for 60 seconds after settling. They verify unchanged baseline,
stable relative altitude, centimeter rounding, and return to zero. A separate
test demonstrates startup-only baseline adaptation. Existing calibration,
conversion timing, failures, gyro/accel/mag, and other-barometer tests also run.
The tests verify the MSP rounding expression; they do not exercise the complete
MSP dispatcher or Configurator GUI.

```text
pio test -c test/imu.ini -e native
pio run -e esp32
```

Logs: `.pio/baro-altitude-tests.log`, `.pio/baro-altitude-build.log`.
Firmware: `.pio/build/esp32/firmware.bin`.
Validation completed: all 23 sensor tests passed and the ESP32 build passed.
The firmware has not been flashed as part of this investigation.
