# BMP180 and LSM303DLHC magnetometer

## Findings

This checkout already has BMP180 support in `Device/BaroBMP085.h`. The
BMP085/BMP180 protocol uses address 0x77 and ID 0x55 at register 0xD0.
`Hardware::begin()` initializes the bus before gyro, accelerometer, magnetometer,
and barometer detection. BMP280 is tried before BMP085/BMP180, but its different
ID prevents it from claiming the BMP180. SPL06 detection remains unchanged.

`ModelConfig` defaults both `baro_dev` and `mag_dev` to NONE. The previous
`docs/LSM303DLHC.md` setup also explicitly retained NONE. These settings skip
probing and explain NO_BARO/NO_MAG if still saved on the board. The saved board
configuration has not been inspected; this is not a measured hardware diagnosis.

The old BMP driver also copied big-endian EEPROM coefficients directly into a
little-endian struct. This corrupts compensation on ESP32, independently of
detection. The patch decodes each coefficient, checks transfer results and invalid
calibration words, and protects against missing temperature compensation and
zero denominators. The sensor layer discards invalid measurements before filters.

Both ESP32 and ESP32-S3 targets enable `ESPFC_I2C_0` and use EspWire through the
existing HAL, not the standalone sketch's Arduino Wire object. Pins and clock
come from saved configuration. Default pins differ (ESP32: 21/22; S3: 9/10), and
the default clock is 800 kHz. Use the actual board's pins and at most 400 kHz for
the LSM303DLHC. No driver hardcodes GPIO25/26. There is no separate BMP180 build
flag to enable. The BMP driver now rejects SPI, which the physical device does
not support.

## Magnetometer identity and AUTO limitation

The native `MagLSM303DLHC` implements `MagDevice`, with checked H43 identity reads,
checked configuration writes/readback, 30 Hz continuous mode, X/Z/Y big-endian
decoding, overflow/short-read rejection, and gauss conversion (1100 counts/gauss
for X/Y, 980 for Z). Axis signs are unchanged. `MagSensor` continues to apply
`mag_align`, board alignment, filtering and calibration; failed reads now skip
filtering.

LSM303DLHC and HMC5883L share address 0x1E AND the H43 signature. There is no unique
documented identity value that can safely distinguish them. Probing reserved
registers or assuming that a nearby accelerometer proves the magnetometer's
identity is deliberately avoided. Select `mag_dev LSM303DLHC` for this hardware;
this branch of the detection manager validates and initializes the sensor without
falling back to HMC on failure. AUTO retains the old detection chain and can label
this sensor HMC5883L; automatic unique LSM303DLHC identification is not provided.
An explicitly selected HMC device at the same address would also pass H43: the
selection is the user's hardware declaration, not an additional chip ID.

Existing HMC5883L, QMC5883L and AK8963 drivers are unchanged. This checkout does
not contain a QMC5883P driver. Existing numeric device IDs and the `BMP085` CLI
choice are preserved. BMP status/logs say `BMP085/BMP180` because their chip ID
does not distinguish the two.

## Configure after flashing

Run `get baro_dev`, `get mag_dev`, `get pin_i2c`, and `get i2c_speed` first to
record the current settings. In the ESP-FC CLI, for the stated classic ESP32 board:

```text
set pin_i2c_sda 25
set pin_i2c_scl 26
set i2c_speed 400
set baro_bus I2C
set baro_dev AUTO
set mag_bus I2C
set mag_dev LSM303DLHC
save
reboot
```

Reboot the board after saving. `baro_dev BMP085` is also accepted; BMP180 shares
that existing device type. Do not reset all settings or overwrite the working
gyro/accelerometer configuration. Legacy barometer detection still follows its
existing SPI/I2C/slave order; `baro_bus` is not a new bus-selection guarantee.

```text
status
logs
get baro_dev
get mag_dev
```

Expected device line with working hardware:

```text
devices: L3G4200D/I2C, LSM303DLHC ACCEL/I2C, BMP085/BMP180/I2C, LSM303DLHC MAG/I2C
```

Mag rate should be 30 Hz. BMP180 now uses OSS=3 (ultra high resolution).
Baro rate is measured from successful pressure updates in one-second windows;
it starts at zero until the first window completes. Expect roughly 30 Hz with
the stated gyro/accel/mag setup, up to 32 Hz with calls every 800 Hz gyro tick.
Other sensor work and bus overhead can lower it. Check plausible, changing measurements
and the I2C error count, including after a cold start and MCU reset.

Keep physical mounting corrections in `mag_align` and board alignment. After
checking axis direction, run `cal mag` and rotate through all orientations for
the existing 30-second calibration. The existing calibration path saves results.

## Focused diagnostics (no permanent loop printing)

`logs` includes `BARO DISABLED: baro_dev NONE` when skipped. When the direct I2C
BMP probe is reached, `BMP180 ID bytes/value (expected 1/85)` reports the byte
count and decimal chip ID (85 = 0x55), followed by the normal detection Y/blank
result. A correct ID followed by failure points to reset/calibration transfers.
No ID log means the probe was skipped or a prior barometer won detection.
The standard `I2C SETUP` log records configured pins and clock.

For compensated pressure/temperature, the existing debug mode is available:

```text
set debug_mode BARO
save
```

After reboot, debug channel 1 = pressure Pa / 10, channel 2 = temperature C * 100,
channel 3 = altitude m * 10. Restore `set debug_mode NONE` and save when finished.

For raw ADC/register troubleshooting, set breakpoints or temporary **throttled**
prints at these exact locations (disable before flight):

- `BaroBMP085::testConnection`: `count`, `whoami` (expected 1, 0x55).
- `BaroBMP085::readTemperature`: `ut` is uncompensated temperature;
  `((_t_fine + 8) >> 4) * 0.1f` is compensated Celsius.
- `BaroBMP085::readPressure`: `up` after the shift is uncompensated pressure;
  the returned expression is compensated Pa, not hPa.
- `MagLSM303DLHC::testConnection`: `id` at each 0x0A..0x0C read; expected H43.
- `MagLSM303DLHC::readMag`: `sample.x/y/z` before assignment are signed counts
  in physical sensor axes. They are also available as `model.state.magRaw`.
- `model.state.baroPressureRaw` / `baroTemperatureRaw` are compensated but
  unfiltered values; they are not the ADC words.

## Build and tests

From the repository root (use the full PlatformIO executable path if not on PATH):

```powershell
pio run -e esp32
pio test -c test/imu.ini -e native
```

Build output: `.pio/build/esp32/firmware.bin`; merged image:
`.pio/build/esp32/firmware_0x00.bin` for offset 0x0. The latter also includes the
bootloader and partition table. This patch does not flash the board.

Initial integration logs: `.pio/baro-mag-build.log`, `.pio/baro-mag-tests.log`.
OSS=3 validation logs: `.pio/bmp180-oss3-build.log`, `.pio/bmp180-oss3-tests.log`.
Final OSS=3 validation: ESP32 build passed; all 21 sensor tests passed (gyro,
accelerometer, magnetometer, BMP180, and BMP280/SPL06 scheduling regression).
Tests cover Bosch's reference compensation values, production oversampling,
invalid ID/calibration/transfers, magnetic init/readback, axis order, signed
decoding, per-axis scaling, short reads, and overflow. Existing gyro and accel
tests run in the same focused host suite. Hardware detection and measurements
still require the checks above; ESP32-S3 has been inspected but not built/tested.

## Files changed for this task

- `lib/Espfc/src/Device/BaroBMP085.h`: endian fix, checked initialization and reads.
- `lib/Espfc/src/Device/BaroDevice.h`: truthful shared BMP085/BMP180 display name.
- `lib/Espfc/src/Device/MagLSM303DLHC.h`: new native magnetometer driver.
- `lib/Espfc/src/Device/MagDevice.h`: appended device ID and CLI choice.
- `lib/Espfc/src/Hardware.h`: explicit magnetometer selection and BMP probe log.
- `lib/Espfc/src/Sensor/BaroSensor.h`: discard invalid samples before filtering.
- `lib/Espfc/src/Sensor/MagSensor.h`: propagate driver read failures.
- `lib/Espfc/src/Cli.h`: MAG suffix for the new sensor's status name.
- `test/test_baro_mag/test_baro_mag.cpp`: focused driver regression tests.
- `test/imu.ini`: include the new suite alongside existing gyro/accel tests.
- `docs/BMP180-LSM303DLHC-MAG.md`: this setup and diagnostic guide.

Pre-existing user edits, including the accelerometer integration and
`platformio.ini`, are retained. Receiver, motor, PID, ESP-NOW and MSP are untouched.

References: [ST LSM303DLHC datasheet](https://www.st.com/resource/en/datasheet/lsm303dlhc.pdf),
[Bosch BMP180 datasheet](https://cdn-shop.adafruit.com/datasheets/BST-BMP180-DS000-09.pdf).

## OSS=3 follow-up

Only four files changed for the oversampling follow-up: `Device/BaroBMP085.h`,
`Sensor/BaroSensor.h` (both under `lib/Espfc/src`),
`test/test_baro_mag/test_baro_mag.cpp`, and this guide.

| Property | Previous | Current |
|---|---|---|
| Pressure OSS | 2 (high resolution) | 3 (ultra high resolution) |
| Command written to 0xF4 | 0xB4 | 0xF4 = 0x34 + (3 << 6) |
| Pressure wait | 13,550 us | 25,550 us |
| Temperature wait | 4,550 us | 4,550 us (unchanged) |
| Nominal rate at 800 Hz gyro | 53 Hz | 32 Hz |
| Status rate | Fixed scheduling estimate | Successful pressure samples/second |

Bosch specifies a 25.5 ms maximum pressure conversion for OSS=3; the driver keeps
the existing 50 us safety margin. The async state machine gets its deadline from
`getDelay()` and never sleeps for a conversion. Its deadline comparison now also
handles the 32-bit microsecond clock rollover. No SensorManager changes were
needed. The init log still shows the nominal rate used for filter setup, while
status shows actual throughput (rounded to integer Hz). Failed pressure samples
do not count; sustained failures report zero after a complete measurement window.

The command's OSS bits already control `UP = packed >> (8 - OSS)`, the B3 factor,
and `50000 >> OSS` in compensation. These equations and the EEPROM byte-order
fix are unchanged. The extra XLSB pressure bits are covered by a regression
vector (UT=27898, packed pressure=0x5D23FF, reference calibration: 69966 Pa).

Temperature, pressure, and configurable altitude LPFs remain active. Their
initialization uses the new nominal sample rate; no new altitude averaging filter
was added. Higher oversampling reduces typical noise, but does not eliminate it:
Bosch lists typical raw altitude RMS noise of 0.30 m at OSS=2 and 0.25 m at OSS=3.

After flashing, no new OSS CLI setting is required: it is the native driver's
fixed pressure mode. Keep the working sensor configuration, wait a few seconds,
and run:

```text
get baro_
status
logs
```

`get baro_` shows `baro_bus`, `baro_dev`, `baro_lpf_type`, and `baro_lpf_freq`.
The BMP085/BMP180 device name and gyro/accel/mag rates should remain unchanged;
only the barometer rate falls. Compare stationary readings under the same LPF
settings. Hardware noise reduction remains to be measured after flashing.
