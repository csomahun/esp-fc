# IR obstacle panel: observation-only integration

GPIO9 is the fixed panel X input on ESP32-S3. External level shifting is required
as supplied by the hardware setup. Firmware uses plain INPUT, no pull resistor,
and CHANGE interrupt. Other targets report UNSUPPORTED_TARGET and never touch
GPIO9. No IR value enters RC, angle/rate commands, PID, mixer, motor, mode,
arming, or failsafe code. No distance is inferred.

## Pin admission

`Espfc::load()` loads the saved configuration before `Espfc::begin()` calls
`SerialManager::begin()`. The IR input checks all `ModelConfig::pin` entries
before any pinMode/interrupt call. It reports the first conflict in enum order:

- INPUT_RX (receiver input)
- OUTPUT_0..OUTPUT_3 on S3 (OUTPUT_4..OUTPUT_7 on targets defining them)
- BUZZER
- SERIAL_0_TX/RX, SERIAL_1_TX/RX, SERIAL_2_TX/RX
- I2C_0_SCL/SDA
- INPUT_ADC_0/1 (voltage/current analog inputs)
- SPI_0_SCK/MOSI/MISO, SPI_CS0/1/2

All assigned pins are reserved, even for currently disabled peripherals. The
UART RX assignment includes the flow input; there is no separate flow pin or
configurable LED GPIO in this model. The optional compile-time ESPFC_DEBUG_PIN
is also checked. A static assertion keeps the resource-name table aligned with
PIN_COUNT. No nonexistent resource is added to the configuration.

Default S3 I2C SDA=9 therefore gives `active=0 valid=0 pin=9
conflict=I2C_0_SDA reason=PIN_CONFLICT`. Boot continues and the conflicting
peripheral is untouched. Target and ModelConfig defaults are unchanged.

Your SDA=18/SCL=17 configuration does not conflict with GPIO9. The motor pins
21/14/12/13, UART0 43/44, flow UART1 RX7/TX-1, and UART2 -1/-1 you supplied
also do not conflict. IR starts if none of the remaining loaded assignments
uses 9; use ir_status to confirm the full actual EEPROM configuration.
Admission is frozen until reboot. No pin remapping is performed.

## Capture, decoding and health

The IRAM_ATTR ISR reads micros and the GPIO9 input register and pushes one
integer edge record into a fixed 128-entry ring (127 usable), or increments its
overflow count. No allocation, logging, formatting, float math or loops occur
in the callback. Arduino's existing GPIO ISR service is reused. This SDK has
CONFIG_ARDUINO_ISR_IRAM disabled, so marking the callback IRAM does not imply
that edges are captured during flash/cache-disabled operations such as save.
Do not use save during timing characterization.

One portMUX protects ring indices, entries and overflow counters; ISR and task
use their respective critical-section APIs. Each task critical section copies
at most one edge. The decoder, filter, CLI and settings all belong to the serial
auxiliary path. They need no cross-core control mailbox. On this repository's
S3 scheduler SerialManager runs in gyroTask, while updateOther owns the PID
work. IR uses the established serial auxiliary hook and adds no task or change
to that scheduler. Processing is capped at 16 edges per visit; no waiting or
catch-up bursts. Queue overflow discards queued edges, invalidates health and
filter evidence, and requires a new gap to synchronize. `dropped_edges` exposes
this fault. No heap buffer or String is used in IR processing/streaming.

- LOW widths SHORT: **250..550 us inclusive**.
- LOW widths LONG: **650..950 us inclusive**.
- All other widths invalidate the entire frame.
- Boundary: continuous HIGH for **at least 10,000 us**, measured rising edge
  to next falling edge, or confirmed by an empty queue and elapsed time.
- The decoder waits for its first observed HIGH gap before assigning slots.
- Exactly four pulses between gaps are required. Missing or extra pulses
  invalidate the group. Validation is deferred to the trailing gap, adding
  roughly 10 ms latency but preventing a fifth pulse from following an already
  accepted frame. A LOW stuck input cannot supply a frame boundary.
- Raw snapshot contains four widths, LONG mask, validity, group sequence and
  the final rising-edge timestamp. Invalid widths above 65535 saturate only the
  diagnostic uint16 field; classification uses the full measured width.
- Slots are 1..4 in wire order. Physical direction mapping is **unknown**; there
  is no directional remap to get wrong in this stage.
- Default hypothesis: LONG means obstacle. Polarity is applied once after S/L
  decoding, never inside pulse classification.
- Each slot requires **2 consecutive obstacle frames** to set its filtered bit,
  **4 consecutive clear frames** to clear it. Counts saturate at 255.
- Invalid frames preserve filtered bits, but break consecutive evidence.
- Sensor fresh only if the last valid frame is **younger than 350 ms**. Startup
  and stale state are invalid; stale state clears filtered bits/evidence and is
  shown as UNKNOWN in debug. A clear mask while invalid is NOT evidence of a
  clear environment. New frames must rebuild confidence after timeout.
- `age_ms=4294967295` means no valid frame has been observed since reset/loss.

## CLI and runtime settings

`ir_status` gives active/pin/conflict/reason even when disabled, freshness, age,
raw S/L code, raw validity, filtered mask, sequence/counters, last frame time,
and update_max_us. `ir_debug` adds widths, polarity, thresholds and per-slot
BLOCKED/CLEAR/UNKNOWN plus hit/clear counters.

`ir_reset` discards the latest raw frame, queued edges, decoder alignment,
counters and filter history; it retains IR settings and boot pin admission.
It does not reset any other sensor or flight state.

Runtime-only CLI settings support normal get/set:

| Parameter | Default | Accepted integers |
| --- | ---: | --- |
| ir_enable | 1 | 0..1 |
| ir_obstacle_is_long | 1 | 0..1 |
| ir_block_count | 2 | 1..100 |
| ir_clear_count | 4 | 1..100 |
| ir_timeout_ms | 350 | 50..5000 |

A setting change discards IR history, preventing evidence from different
polarities/filter settings from mixing. Enable toggles attach/detach in the
owning update context using the boot reservation result. `save` does not store
these settings: EEPROM layout/version and existing FLOW HOLD persistence are
unchanged. On reboot defaults above return.

`ir_stream 1..3600`, `ir_stream status`, `ir_stream off` use the existing
hardware UART MSP CLI admission and real UART TX-ring capacity check. Native
USB/WiFi are excluded because their existing write path is not guaranteed
nonblocking. **ir_debug and ir_status work on native USB**. To stream, connect
through the hardware UART MSP CLI (a USB-to-UART bridge is supported).

CSV columns: `IR,ms,sequence,rawcode,filteredmask,w1,w2,w3,w4,valid`.
Changes are reported at most 10 Hz, with a 1 Hz heartbeat when unchanged. This
is a diagnostic snapshot stream, not a lossless raw-frame recorder. One fixed
160-byte row is queued; each pump writes at most 64 bytes within known ring
capacity. Backpressure delays/coalesces snapshots. Timeout is nonblocking and
queues AUTO STOP behind any partial row. IR streaming and FLOW streaming/capture
are mutually exclusive to avoid mixed rows; sensor processing continues.
Starting another IR duration restarts the timer. Stream start/stop changes no
sensor/control state.

## Build and bench verification (firmware is not flashed by the agent)

Build: `pio run -e esp32s3` (existing 16 MB board/environment unchanged).
Tests: `pio test -c test/imu.ini -e native` includes test_ir_obstacle and all
existing focused sensor/FLOW suites.

After flashing yourself, leave the aircraft stationary for startup FLOW zero
calibration, then run:

```text
status
flow_calibration_status
get pin_
flow_debug
ir_status
ir_debug
get ir_
ir_reset
ir_stream 30
```

The stream command requires hardware UART CLI as above. Move/rotate a reflective
target around the panel. Expect raw examples LLLL, LSLL, LLSL, LLLS, SLLL; record
slot/direction and polarity evidence instead of assigning directions in code.
After automatic stop:

```text
ir_stream status
ir_debug
flow_debug
status
```

Compare valid/invalid frame counts, dropped_edges, flow valid/invalid counts,
and the normal loop/gyro rate (~1000 Hz). Check update_max_us. Compare a second
run with `set ir_enable 0` then `status`, followed by `set ir_enable 1`.
Unplug X: within 350 ms sensor validity must drop without flight intervention.
On USB use repeated snapshots instead of streaming. Verify actual pulse widths,
HIGH-gap distribution, physical mapping and LONG polarity on hardware.

Host tests/build cannot measure physical interrupt load or confirm the 1000 Hz
rate on this board. The code bounds auxiliary work; the bench measurements above
are still required. Extremely noisy edges may create high IRQ load despite the
bounded ring. The module provides binary information only, never distance.

## Verification results

- `pio test -c test/imu.ini -e native`: **143/143 passed**, seven suites,
  including 15 IR cases, all FLOW HOLD cases and existing sensor/estimator tests.
- `pio run -e esp32s3`: **SUCCESS**, flash 966717 / 6553600 bytes (14.8%),
  static RAM 93304 / 327680 bytes (28.5%). Existing framework uartSetPins warning
  remains; no IR compile warnings. Logs: `.pio/ir-tests.log`, `.pio/ir-s3-build.log`.
- No flashing, hardware pulse capture, or on-device loop-rate measurement was
  performed. Slot directions and polarity remain hypotheses to test physically.

IR files created: `lib/Espfc/src/IrObstacle.h`,
`lib/Espfc/src/Sensor/IrObstacleInput.h`,
`lib/Espfc/src/Sensor/IrObstacleInput.cpp`,
`test/test_ir_obstacle/test_ir_obstacle.cpp`, and this document.
IR integration files modified: `lib/Espfc/src/Model.h`,
`lib/Espfc/src/SerialManager.h`, `lib/Espfc/src/SerialManager.cpp`,
`lib/Espfc/src/Cli.h`, `test/imu.ini`.

The preceding startup-calibration work was also documented in
`docs/FLOW-STARTUP-CALIBRATION.md`, with obsolete manual-only startup wording
updated in `docs/FLOW-HOLD-PERSISTENCE.md` and `docs/FLOW-HOLD-V2.md`.
