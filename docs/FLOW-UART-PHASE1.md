# Experimental optical-flow UART acquisition (phase 1)

This feature only acquires and reports packets. It does not feed any controller,
fusion, altitude, position, velocity, flight mode, or mixer. It is disabled by
default and does not change existing port assignments or ModelConfig layout.

## Serial architecture and port choice

`Device/SerialDevice.h` defines the Stream-based interface and serial functions.
`Device/SerialDeviceAdapter.h` wraps the target's HardwareSerial instances.
`Target/TargetESP32.h` supplies UART0/1/2, pins, and default functions;
`Target/TargetEsp32Common.h::targetSerialInit` applies baud, 8N1, inversion and
remapped pins. `SerialManager::begin` opens the configured ports. Its `update`
services one port per invocation, round-robin, from `Espfc::update`.

MSP consumes bytes in `MspProcessor` and unconsumed CLI bytes go to `Cli`.
RX_SERIAL ports are excluded from that reader; `Input` selects their serial
receiver driver, which reads them independently. ESP-NOW uses `InputEspNow`, not
a hardware UART. Flow has its own exclusive reader in SerialManager, with at
most 64 bytes consumed per visit. No blocking Stream reads are used.

Classic ESP32 defaults:

| CLI port | Hardware | Default assignment | Default RX/TX |
|---|---|---|---|
| serial_0 | UART0 | MSP and debug | 3 / 1 |
| serial_1 | UART1 | second MSP port | 32 / 33 |
| serial_2 | UART2 | serial receiver | 16 / 17 |

No UART is proven free from those defaults. The proposed choice is UART1 only
if its second MSP connection is unused. Board EEPROM settings and actual wiring
have not been inspected. First record `get serial_`, `get pin_serial_`, and the
other pin assignments; ensure the chosen RX GPIO is not used by motors or another
peripheral. Keep UART0 for MSP/debug and keep any receiver UART assigned to RX.

## Configuration

The new project-local function bit is `SERIAL_FUNCTION_FLOW_UART = 131072`
(1 << 17). Use the existing serial function mask and baud fields; no flow_dev,
flow_serial, or flow_baud duplicates were added. A baud value of zero falls back
to 115200 for flow. Flow requires a hardware UART, a configured RX pin, exclusive
function mask, and a port other than the debug UART. Only one flow port is
activated. A mixed mask logs `FLOW REJECT shared UART` and leaves existing
MSP/receiver/telemetry processing in charge. Invalid standalone selections are
skipped and logged where the port/pin path is reached.

**Only after confirming UART1 and GPIO32 are unused**, this is an exact example:

```text
get serial_
get pin_serial_
set pin_serial_1_rx 32
set pin_serial_1_tx -1
set serial_1 131072 115200 0
save
reboot
```

Connect module TX to the configured RX and share ground, using compatible logic
levels. Module RX is not needed. Driver has no GPIO constants. Flow forces HAL
TX to -1 and never writes commands to the module. The configured ESP32 framework
accepts RX specified with TX=-1; hardware pin behavior remains to be verified on
the board. Other architectures are not validated by this ESP32 build.

Disable and release the example port:

```text
set serial_1 0 115200 0
save
reboot
```

Alternatively restore the exact serial/pin settings recorded before this task.
Do not OR 131072 into a used port's mask. Do not overwrite UART2 if it is your
receiver. These commands are a conditional example, not a claim that your saved
UART1 or GPIO32 is free.

The function is project-local, not a verified Betaflight GUI function. MSPv2 can
carry the existing 32-bit mask; legacy MSPv1 serial configuration has only 16
bits and cannot represent it. Configure via CLI, and avoid saving a Ports-tab
configuration that may drop/replace this experimental bit. MSP protocol code is
unchanged.

## Framing and sample meaning

Framing is exactly 14 bytes, beginning 77 0E and ending 99. The second byte is
treated as a required signature, not a proven variable-length protocol field.
Signed little-endian candidate motion fields are decoded at offsets 2/4/7/9.
Offsets 6, 11, 12 and the entire original packet are retained.

All four supplied captures have equal raw/repeat X and Y. They do not establish
that these pairs must always match. A mismatch is still accepted and counted;
no voting, axis transforms, integration, or scaling to physical units occurs.
Bytes 6/11/12 remain unidentified; they are not called quality or checksum.

On a bad footer/header the parser retains an overlapping 77 0E prefix, including
a trailing lone 77, and continues. It does not restart on a 77 inside a valid
payload. After 100 ms without another consumed byte a partial candidate is
discarded. The latest complete sample becomes invalid after 250 ms without a
new complete frame; its data remain visible for diagnostics. These are host-side
timeout choices, not discovered protocol constants.

There is **no verified checksum**. Payload corruption that preserves framing
cannot be detected. Nor can a false complete header/footer combination be
distinguished from a genuine frame. `valid` means framing-valid and recently
received, not physically trustworthy motion. UART electrical errors are not
exposed by the current generic SerialDevice interface.

## Diagnostics

```text
status
flow_debug
logs
```

Status adds only `flow rate: XX Hz`. The rate counts decoded valid frames over
one-second windows, rounded to integer Hz; it is zero before the first window
and becomes zero after an empty window. It is not hardcoded to 25. Timestamp and
age refer to host decoding time, since wire/sample timing is unknown. Buffered
bursts may therefore distort short-term rate/age.

Illustrative snapshot after receiving the first supplied motion frame:

```text
FLOW DEBUG:
active=1
serial_index=1
rate_hz=25
valid_frames=1234
invalid_frames=0
header_errors=0
footer_errors=0
timeout_errors=0
mismatch_frames=0
raw_x=-24
raw_y=-15
repeat_x=-24
repeat_y=-15
field6=233
field11=0
field12=233
age_ms=18
sample_valid=1
packet=77 0E E8 FF F1 FF E9 E8 FF F1 FF 00 E9 99
```

Numbers above are examples, not hardware measurements. `active` means the UART
was assigned/opened, not that a module was detected. `sample_valid` is false
until a frame arrives or after staleness. `age_ms=NA` means no complete frame
has arrived. Before that, the printed packet is all zeros.

Counter definitions:
- valid_frames: complete framing-valid packets, including mismatches.
- invalid_frames: rejected header/footer candidates or partial-frame timeouts.
- header_errors: each discarded non-77 byte while seeking a header, plus wrong
  second-byte candidates. It is not a packet-loss estimate.
- footer_errors: full candidates with the wrong last byte.
- timeout_errors: partial candidates idle for at least 100 ms.
- mismatch_frames: either raw/repeat pair differs.

Snapshots are on demand; no Serial output is added to the sensor/control loop.
Counters and parser state reset on reboot. Confirm approximately 25 Hz on real
hardware, move each direction, inspect both pairs and all unknown fields, unplug
the module to verify staleness, then reconnect to verify recovery. Preserve the
working barometer/gyro/accel/mag configuration. Do not infer axis meaning from
the provisional X/Y labels alone.

## Files and validation

- `lib/Espfc/src/Device/FlowUart.h`: sample/state, parser, bounded UART draining.
- `lib/Espfc/src/Device/SerialDevice.h`: project-local function bit.
- `lib/Espfc/src/Model.h`: preserve that bit during configuration sanitization.
- `lib/Espfc/src/ModelState.h`: decoded diagnostic state (not saved config).
- `lib/Espfc/src/SerialManager.h` and `.cpp`: ownership, exclusive UART setup/update.
- `lib/Espfc/src/Cli.h`: flow_debug and status rate.
- `test/test_flow_uart/test_flow_uart.cpp`: parser tests and a fake serial source.
- `test/imu.ini`: include flow alongside all custom sensor regressions.
- `docs/FLOW-UART-PHASE1.md`: this guide.

```text
pio test -c test/imu.ini -e native
pio run -e esp32
```

Tests cover all four supplied packets, every split point, batched packets,
bounded work, noise, wrong header/footer, deleted/inserted bytes, overlapping
recovery, embedded header bytes, unknown fields, mismatches, signed boundaries,
partial timeout, stale samples, measured rate, clock rollover and reset.
Synthetic 40 ms input measures 25 Hz. Actual module rate is unmeasured here.
Logs: `.pio/flow-tests.log`, `.pio/flow-build.log`.

Validation: all 29 cases in the custom sensor/device suite passed (23 existing,
6 new flow tests). The ESP32 build passed: 80,944 bytes RAM, 976,285 bytes flash.
It reported one warning in unchanged blackbox C code. Firmware was not flashed.
The repository-wide `pio test -e native` was also attempted, but its build is
blocked by existing Windows/ArduinoFake ambiguous Print/String overloads in
CLI/Logger, before the remaining suites can execute; see
`.pio/flow-all-native-tests.log`. This is not a pass for the full native suite.

## Motion-test accumulation follow-up

Hardware has now been reported working on serial_index=1 at 25 Hz, with rare
raw/repeat mismatches. Keep that working UART configuration unchanged.

New command:

```text
flow_reset
```

Confirmation: `FLOW accumulation reset.` No save or reboot is needed. It clears
only diagnostic sums, sample count, field min/max, equality counts, window
mismatches, and the window timestamp. UART, parser (including partial frames),
latest sample, measured rate, configuration, and lifetime counters are untouched.
Accumulation begins automatically at startup and continues until the next reset;
`flow_debug` takes a snapshot and does not stop or clear the window.

All sums are over complete framing-valid decoded samples. Raw/repeat mismatches
are included independently in both pairs' sums. There is still no verified
checksum: payload corruption that preserves framing cannot be identified or
excluded. Fields remain named field6/field12; their meaning is unproven.

`flow_debug` retains all existing output, followed by a separate section. Example
for 25 samples with raw/repeat X=100, Y=-10, fields 6/12=240:

```text
ACCUMULATED:
samples=25
window_ms=1000
sum_raw_x=2500
sum_raw_y=-250
sum_repeat_x=2500
sum_repeat_y=-250
avg_raw_x=100.000
avg_raw_y=-10.000
avg_repeat_x=100.000
avg_repeat_y=-10.000
avg_field6=240.000
min_field6=240
max_field6=240
avg_field12=240.000
min_field12=240
max_field12=240
accumulated_mismatch_frames=0
field6_eq_field12=25
field6_ne_field12=0
```

Zero samples show zero averages and displayed min/max of zero. Internally minima
start at 255 so the first sample initializes them correctly. Motion sums use
signed 64-bit integers; field sums use unsigned 64-bit integers. Exact motion
sums print as decimal integers without narrowing to 32 bits. Counts are uint32_t
(roughly 5.4 years at 25 Hz before wrapping); several-minute tests are well within
range. `window_ms` uses unsigned microsecond subtraction, handling a clock wrap
but wrapping its elapsed-time display after about 71.6 minutes. Reset before each
controlled test. `1000 * samples / window_ms` estimates window rate when time is
nonzero; this does not alter the existing measured rate.

The boundary is host decoding, not exposure time: a queued or partial frame that
finishes decoding after reset enters the new window. Both parser updates and CLI
commands run synchronously through SerialManager on the same task. A debug
snapshot copies the window before printing; acquisition resumes afterward.

### Controlled movement tests

Keep camera orientation, height, lighting, surface texture, and test duration as
consistent as possible. For each row, run `flow_reset`, perform the action, then
run `flow_debug` promptly and save the whole output:

| Test | Action between commands |
|---|---|
| A: stationary | Hold still for 2 seconds |
| B: right | Move 30–50 cm right |
| C: left | Move 30–50 cm left |
| D: forward | Move 30–50 cm forward |
| E: backward | Move 30–50 cm backward |

Record samples/window_ms, all four sums, field6/field12 averages and min/max,
accumulated_mismatch_frames, and both field equality counts. At 25 Hz the
stationary window should contain approximately 50 samples, plus command timing.
These are sums of provisional protocol values, not meters, velocity, or position.
No orientation/sign interpretation is applied in code.

### Unknown-field tests

For each condition below, run `flow_reset`, wait approximately 2 seconds, then
run `flow_debug` and save the same fields. Change one condition at a time:

1. Textured surface.
2. Plain white paper.
3. Very low light.
4. Increasing camera-to-ground distances (record each distance).

Compare field6/field12 averages, extrema, and equality counts. Systematic changes
may provide evidence about their meaning; the code does not label them quality
or confidence.

### Follow-up files and tests

Only four files changed for accumulation: `lib/Espfc/src/Device/FlowUart.h`,
`lib/Espfc/src/Cli.h`, `test/test_flow_uart/test_flow_uart.cpp`, and this guide.
No flight-control consumers were added; UART/parser framing rules are unchanged.
Four new tests cover the 25-frame example, positive/negative axes and int16
extremes; unequal fields, averages/min/max and malformed-frame exclusion;
window-only reset including zero-sample averages and partial-frame/rate
preservation; and sums beyond signed 32-bit range plus clock rollover.

Validation logs: `.pio/flow-accum-tests.log`, `.pio/flow-accum-build.log`.
All 33 current sensor/device cases passed, including all 10 flow parser/diagnostic
tests. ESP32 firmware builds successfully; no hardware flashing was performed.
