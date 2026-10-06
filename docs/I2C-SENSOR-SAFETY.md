# I2C sensor freshness and fail-safe report

## Confirmed findings

The ESP32-S3 target selects EspWire software I2C through TargetESP32s3.h and Target.h. Hardware initialization uses the loaded configuration pins and speed. Default pin definitions and configured bus speed are unchanged.

The original gyro driver returned failure without overwriting its vector, but SensorManager still scheduled filtering/control work. The retained gyro sample could therefore be filtered and integrated repeatedly while RC, FLOW, Blackbox and the scheduler continued running. The transient I2C arming-disable flag did not disarm an already armed aircraft.

BusI2C previously ignored the register-pointer write transaction result before requesting data. EspWire clock-stretch waits did not verify that SCL actually rose before accepting ACK/data. Its buffer-drain timeout did not bound the preceding synchronous transfer. The old status routine also contained a non-decrementing loop counter; that routine was not on the previous sensor read path, so it is not established as the cause of this incident.

These are confirmed software defects, not proof of the initiating electrical fault. Noise, pull-ups/rise time, power/ground faults, bus loading and software-I2C preemption remain hypotheses.

The supplied Downloads CSV contains 7,170 rows spanning 9.303744 seconds. Its longest identical three-axis gyroADC run is 31.220 ms at zero; it does not contain the reported 1.39/1.59-second nonzero freezes. This limits what that particular file can corroborate.

## Sensor path

All devices use Device/BusI2C -> Device/I2cTransaction -> EspWire -> esp_twi. Reads now check pointer-write status, exact returned length and every byte before copying a complete sample to the caller. Failed/partial reads leave caller data unchanged. BusDevice bit helpers no longer interpret -1 as success.

| Sensor | Driver and consumer | Freshness publication |
|---|---|---|
| L3G4200D | Device/GyroL3G4200D.h -> Sensor/GyroSensor.cpp | STATUS_REG 0x27 ZYXDA, complete six-byte burst, then stored sampled vector |
| LSM303DLHC acceleration | Device/AccelLSM303DLHC.h -> Sensor/AccelSensor.h | STATUS_REG_A 0x27 ZYXDA and complete six-byte burst |
| HMC5883L | Device/MagHMC5338L.h -> Sensor/MagSensor.h (repository spelling) | Ready/unlocked complete six-byte burst; overflow rejected |
| BMP085/180 | Device/BaroBMP085.h -> Sensor/BaroSensor.h | Accepted finite compensated pressure; temperature/conversion failures counted |

The BMP driver already checked conversion/temperature validity and returned NaN on failure. Its compensation equation is unchanged. The HMC driver previously ignored the burst result; it now checks reads and initialization writes. HMC locked data is drained but not published as fresh.

Each sensor records last successful update, successful sample count, consecutive and total failures, and not-ready count. Not-ready does not refresh the timestamp and is distinct from a transport failure. Equal numerical readings are allowed when hardware reports fresh data.

Data-ready definitions follow the original ST datasheets: [L3G4200D, section 7.9](https://digilent.com/reference/_media/reference/pmod/pmodgyro/stmicroelectronics-l3g4200d-datasheet.pdf), [LSM303DLHC](https://www.st.com/resource/en/datasheet/lsm303dlhc.pdf).

## Safety behavior

- Gyro stale threshold: 25 ms, approximately 20 periods at 800 Hz. No new filtering or PID integration occurs for a duplicate sample sequence. Brief missing updates hold the previous command until the freshness deadline.
- At gyro expiry while armed, latch a sensor fault, invoke normal disarm with FAILSAFE reason, clear control corrections/integrator runtime state, and use the existing disarmed motor-output path. PID gains and motor mapping are unchanged.
- Accel stale threshold: 100 ms. ANGLE operation disarms on stale acceleration. Rate operation with fresh gyro is not directly disarmed by an accel, baro or mag fault.
- Baro and mag freshness thresholds: 250 ms. Stale accel/gyro stop attitude fusion; stale mag is excluded where used. Invalid motion samples propagate to the existing height/FLOW validity handling.
- A motor-output safety interlock also checks freshness. If the producer stops posting events, the consumer checks unsafe state every 2.5 ms while its queue is empty. This cannot protect against a whole-MCU/control-core stall.
- Recovery never resumes flight automatically. Fault acknowledgement requires disarmed state, arm switch OFF and 500 ms of fresh gyro updates without read failures; accel freshness is also required for an accel fault. A later deliberate arm action is required.

Sensor disarm uses the existing disarm infrastructure but does not push into the producer-owned event queue from the consumer core. Blackbox observes mode state normally. RX failsafe phase can remain IDLE: inspect sensor flags and disarm reason rather than assuming an RX failure.

## Bounded recovery

Software-I2C transfers now verify SCL rise, limit clock stretching to approximately 230 us, and have a 2 ms whole-transfer deadline. Register selection and reading are separate transfers, so a complete register read may consume about 4 ms plus preemption/overhead. Timeout releases both lines and reports failure.

Recovery runs only while disarmed, on the bus-owning task between transactions. Three failures trigger eligibility; attempts are at least one second apart, with at most three per continuous outage. One hundred consecutive successful transactions plus fresh gyro reset the attempt budget.

Recovery releases lines, generates up to nine open-drain clock pulses, generates STOP and verifies idle levels. It then checks gyro identity where applicable. It preserves configured pins/speed and does not perform blocking sensor reinitialization. A recovery success indicates released lines and successful identity probe, not guaranteed sensor configuration after a brownout. Missing-at-boot devices are not redetected. Permanent faults require repair/reboot.

Bus health becomes healthy after 100 consecutive successful transactions. Last error is historical and can remain nonzero after recovery. Runtime transaction counters exclude boot detection probes. Error codes: 0 NONE, 1 TX_BUFFER, 2 ADDRESS_NACK, 3 DATA_NACK, 4 BUS_BUSY, 5 CLOCK_TIMEOUT, 6 SHORT_READ, 7 IDENTITY_MISMATCH.

## Diagnostics

`i2c_health` reports per-sensor age, last success, freshness, failure/not-ready counters; bus errors and last address/register; recovery attempts/results; latched faults/trip counts; and the last 16 freshness/recovery transition events. Events use bounded RAM, with no unsolicited Serial output.

To select logging manually (not applied by this change):

```text
set debug_mode I2C_HEALTH
save
```

| Blackbox field | Meaning |
|---|---|
| debug[0] | Gyro age, ms |
| debug[1] | Accel age, ms |
| debug[2] | Baro age, ms |
| debug[3] | Mag age, ms |
| debug[4] | Consecutive gyro failed reads, excluding not-ready |
| debug[5] | Total failed I2C transactions |
| debug[6] | Recovery attempt count |
| debug[7] | Flags below |

Flags: bit 0 gyro fresh; 1 accel fresh; 2 baro fresh; 3 mag fresh; 4 bus healthy; 5 recovery active or attempted within the last second; 6 gyro fault latched; 7 armed; 8 accel fault latched.

Ages/counters saturate at 32767; never-updated ages use 32767. CLI retains full counters. The enum is appended in both ESP-FC and Betaflight definitions; existing enum values and EEPROM layout/version are unchanged. Standard gyro/PID/motor Blackbox fields are unchanged.

## Files changed for this task

Paths relative to repository root; unrelated pre-existing FLOW/height edits are not part of this list.

- `lib/EspWire/src/{EspWire.h,EspWire.cpp,esp_twi.h,esp_twi.cpp}`: verified transfers, deadlines and bus clear.
- `lib/Espfc/src/Device/{I2cTransaction.h,BusI2C.h,BusI2C.cpp,BusDevice.h}`: transactional validation/counters/recovery.
- `lib/Espfc/src/Device/{GyroL3G4200D.h,AccelLSM303DLHC.h,MagHMC5338L.h,GyroDevice.h,AccelDevice.h,MagDevice.h}`: read validity and documented return contract.
- `lib/Espfc/src/SensorHealth.h`: freshness, fault/recovery state and diagnostics.
- `lib/Espfc/src/Sensor/{GyroSensor.h,GyroSensor.cpp,AccelSensor.h,MagSensor.h,BaroSensor.h}`: successful-update accounting and sequence handling.
- `lib/Espfc/src/{SensorManager.cpp,Fusion.cpp,Controller.h,Controller.cpp,Model.h,Actuator.h,Espfc.h,Espfc.cpp,Hardware.h}` and `lib/Espfc/src/Output/Mixer.cpp`: freshness gates, normal disarm/output interlock, recovery service and empty-queue watchdog.
- `lib/Espfc/src/{Cli.h,ModelConfig.h,Blackbox/Blackbox.cpp}` and `lib/betaflight/src/platform.h`: CLI and Blackbox diagnostics.
- `test/test_i2c_health/{test_i2c_health.cpp,twi_fault_test.cpp}`: new regression suite.
- `test/test_gyro_l3g4200d/test_gyro_l3g4200d.cpp`, `test/test_accel_lsm303dlhc/test_accel_lsm303dlhc.cpp`, `test/imu_sources.py`, `test/all_native_sources.py`: driver tests and native build wiring.
- `docs/I2C-SENSOR-SAFETY.md`: this report.

## Validation and hardware procedure

Full native suite: **344/344 passed across 15 suites** using `pio test -c test/all_native.ini -e native`. Coverage includes real driver failure paths, no-data-ready, duplicate samples, exact timeout/wraparound, normal QUADX disarmed outputs, rearm holdoff, secondary-sensor isolation, recovery limits, pointer-write/partial-read failures, and the actual software-I2C implementation under simulated stuck lines/NACK/deadlines. Log: `.pio/i2c-all-tests.log`.

Build target: `pio run -e esp32s3`: **PASS**. RAM 238,280 / 327,680 bytes (72.7%); flash 1,045,429 / 6,553,600 bytes (16.0%). Build log: `.pio/i2c-safety-build.log`. Firmware has not been flashed.

With propellers removed, first verify healthy ages/counters using `i2c_health` and record I2C_HEALTH Blackbox data. Use a controlled fault-injection setup to interrupt sensor communication; verify gyro age reaches the threshold, armed state clears, outputs enter their configured disarmed state, and no stale integration continues. Restore communication, verify no automatic rearm, then switch arm OFF and confirm the fresh-data holdoff. Separately verify secondary sensor failures and bounded disarmed recovery. Do not create uncontrolled powered pin shorts.

Host tests do not establish real interrupt latency, electrical recovery, brownout behavior or flight safety. Logic-analyzer measurements of SDA/SCL and hardware fault tests are still needed. An ADC that returns plausible data with valid ready/ACK signals cannot be identified by transport freshness alone.
