# HC-SR04 ground-distance source (2026-10-19)

## Path and scope

Old: SensorManager::begin -> TofDevice/VL53L0X I2C initialization and phased
reads -> TofFilter -> hoverMailbox -> selectHoverHeight -> MotionEstimator/FLOW
and the existing AltitudeHold/controller path.

New: GPIO39 CHANGE interrupt -> HcSr04Pulse -> SonarDevice::update -> the SAME
TofFilter -> the SAME hoverMailbox, selection and controller paths. GPIO10 is
TRIG. Pulse conversion produces millimeters (`echo_us * 0.1715` rounded), and
TofFilter continues using meters and meters/second. No FLOW, gyro, fusion,
receiver, motor/mixer, barometer or magnetometer processing was changed.

SensorManager now owns SonarDevice instead of TofDevice. No active code creates
or initializes the VL53L0X driver. Device/TofDevice.h and Device/VL53L0X remain
for historical tests/source compatibility. The unused Model::tofBus pointer and
address-specific I2C timeout support remain; sonar never uses them. General I2C
initialization and other sensor discovery remain unchanged.

## GPIO evidence and guard

The supplied Oct 18 build's CLI dump assigns motors to 12/13/21/14, I2C SCL/SDA
to 17/18, UART1 RX to 7, and disables SPI pins. Neither 10 nor 39 is assigned.
This resolves the earlier conflict with target DEFAULTS (SCL=10, motor0=39).
The supplied dump has a truncated middle section, but includes the pin table.
It was read as evidence; its `defaults`/`save` text was not executed.

Before touching either sonar GPIO, begin checks ALL configured pin entries.
Any match on 10 or 39 leaves sonar uninitialized and sets pin_conflict=1; it
does not remap any existing peripheral. This is deliberately conservative even
for configured but unused peripherals. A factory/default configuration therefore
cannot activate sonar on the default motor/I2C pins. The check cannot discover
external wiring or pins used outside this configuration table.

HC_SR04_TRIG_PIN and HC_SR04_ECHO_PIN are named board-wiring definitions at the
adapter boundary, separate from the reusable pulse state machine. Current build
uses 10/39. There is no automatic pin assignment or configuration migration.

## Timing, filtering and failure handling

HcSr04Pulse::PERIOD_US=50000 (nominal 20 Hz), TIMEOUT_US=25000 from trigger start,
MIN_MM=50 and MAX_MM=3000 are named acquisition constants. Sensor-task service
can delay a trigger; it never sends catch-up bursts. ECHO rising and falling
timestamps are host micros() captured in the ISR. A completed pulse is consumed
once, using its falling-edge timestamp, not the later polling timestamp.
Late edges at/after the deadline cannot complete a valid measurement. No rise,
no fall and already-high ECHO all report timeout. Micros wrap is supported.

The ONLY explicit busy wait is the bounded trigger: LOW 2 us, HIGH 10 us, LOW.
Interrupt preemption may lengthen this pulse; no interrupt masking surrounds
the trigger delays. There is no pulseIn, echo polling loop, echo-duration wait,
allocation or logging in the measurement path. A short portMUX critical section
serializes ISR/task pulse state access; it contains no delay or sensor bus call.
The ISR is placed in IRAM and records only level/time/state.

Out-of-physical-range pulses never enter the height filter. In-range pulses
must ALSO pass the existing configured ToF range and attitude policy. Existing
PT1 height/velocity filters provide lightweight smoothing without adding a median
window or another filter delay. The raw beam distance remains visible.
Vertical height is distance*cos(roll)*cos(pitch), with radians from the existing
accepted IMU. The configured tilt limit applies with an additional sonar ceiling
of SonarDevice::MAX_TILT_DEG=25. Rejected tilt does not update filter state.

Rejected pulses/timeouts never overwrite accepted filtered height with zero.
Existing last-valid retention remains strictly <150000 us from the accepted
falling edge. Failure arrivals never renew that timestamp. Hard IMU/tilt/config
failures retain their existing immediate rejection behavior. No valid initial
measurement means no eligible height. The normal source-4 selection, estimator
height bounds, airborne activation, freshness and controller gates still apply.

## Configuration and diagnostics

Existing names/layout/defaults are preserved; there are no duplicate sonar
settings or new EEPROM schema. `tof_enable` now enables the HC-SR04 source.
Existing `tof_min_height_m`, `tof_max_height_m`, `tof_max_tilt_deg`, `tof_lpf_hz`
and `tof_velocity_lpf_hz` configure the same downstream processing.

The supplied configuration remains 0.05..1.5 m, 20 degrees, 5 Hz height and 3 Hz
velocity filtering. It is NOT silently widened to 3 m or changed to 25 degrees.
The physical driver accepts 0.05..3 m; the existing settings validator currently
allows a maximum height up to 2 m, and independent estimator bounds still apply.
Supporting control above those existing policy limits is a separate change.
Existing `flow_height_source=1` continues to require this ground-distance source.
Factory tof_enable=0 remains unchanged; the supplied aircraft has it enabled.

New read-only `sonar_debug` uses a coherent hoverMailbox snapshot, with no waits
or streaming. It prints enable/initialization/pin conflict, raw beam meters,
filtered vertical meters, vertical meters, raw-current and bounded control
validity, retention, accepted age, most recent completed echo duration, timeouts,
rejections, current service roll/pitch in radians, tilt eligibility, snapshot age
and existing error/rejection codes. A timeout leaves the previous raw distance
and echo duration visible with explicit invalidity/counters; these are not a new
measurement. Age UINT32_MAX means no accepted sample exists. initialized means
GPIO setup succeeded; present means an echo was seen, not proof of target quality.

`tof_status` identifies source=HC_SR04 and the 50 ms/25 ms acquisition timing.
Other existing height/ToF diagnostics and Blackbox layouts remain available.
Status 11 is an internal adapter acceptance tag consumed by the legacy filter,
not a physical ST range-status measurement from the sonar. No new Blackbox mode.

## Bench procedure (manual)

No upload/settings save/motor action is part of this implementation.
After separately installing the reviewed build, remove propellers, remain
disarmed, preserve the full configuration and verify actual motor/I2C pin maps.
Supply sonar from 5 V/common ground with the existing external 3.3 V ECHO divider.

```
get tof_enable
get tof_min_height_m
get tof_max_height_m
get tof_max_tilt_deg
sonar_debug
tof_status
tof_height_diag_status
```

Require pin_conflict=0 and initialized=1. Wait for IMU calibration. Use a broad,
flat target at measured 0.2/0.6/1 m, then move it slowly; check raw and filtered
meters and accepted age. Verify TRIG period/width and ECHO timing with a scope
or logic analyzer: ~0.6 m corresponds to ~3499 us. Tilt within the configured
limit and check cosine correction. Beyond the configured tilt limit, raw data
must not become eligible control height.

Remove/absorb the target or disconnect ECHO with power handled appropriately.
Timeouts/rejections must increase, raw validity must drop, accepted age must
continue increasing and control validity must drop at 150 ms. It must never
report a fabricated zero valid height. Restore the target and check recovery.
Repeat while observing existing gyro/publication timing diagnostics to assess
real scheduling overhead. No physical cadence/accuracy/flight result is claimed
from host tests or compilation. Do not enable altitude control for these checks.

## Changed files and verification

Device/HcSr04.h: reusable pulse state/timing/conversion.
Device/SonarDevice.h/.cpp: GPIO adapter, ISR, timeout/range handling, existing filter.
SensorManager.h/.cpp: replace the active range source only.
Control/Hover.h: runtime sonar diagnostics, no persisted layout change.
Control/HoverDiagnostics.h and Cli.h: accurate source/timing and sonar_debug.
test/test_flow_hold/test_flow_hold.cpp and hover_tests.h: pulse conversion,
rise/fall timeout, wrap, pin conflict, retained filter behavior and source text.
All runtime paths above are under lib/Espfc/src.

Verification commands:
```
pio test -c test/all_native.ini -e native
pio run -e esp32s3
git diff --check
```
Logs: .pio/sonar-native.log and .pio/sonar-build.log. Final results are recorded
after completion below. Native tests do not execute GPIO interrupt hardware or
prove pulse timing under real flight load.

Final full native suite: **496/496 PASS, 15 groups**. After the final ISR/caller
timestamp interleaving guard, focused height/sonar regressions: **122/122 PASS**
(`.pio/sonar-focused.log`). ESP32-S3 build: **SUCCESS**, static RAM
**258792 / 327680 bytes**, flash **1143681 / 6553600 bytes**. Actual Xtensa
Cli::execute frame: **1056 / 1536-byte budget**. `git diff --check`: PASS.
The compiled ISR has a 32-byte frame and inline pulse-state stores; this does
not establish full nested stack usage or real hardware interrupt latency.
No flash, settings save, arm or motor operation was performed.
