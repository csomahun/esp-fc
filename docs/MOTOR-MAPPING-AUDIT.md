# ESP32-S3 motor mapping audit (2026-10-04)

Scope: current working tree, including earlier uncommitted control changes.
The live mapping below is the user's CLI report and individual motor verification,
not a new hardware read. No flash or aircraft settings were applied.

The ordinary QUADX path has no additional motor permutation. With a valid saved
12,13,21,14 map loaded before startup, the historical 21,14,12,13 map does not
affect that boot. This audit does not establish the cause of the flight departure.

| Logical index | Physical corner (top view, nose forward) | Saved GPIO | Old S3 default | New S3 default |
|---|---|---|---|---|
| motor[0], M1 | right rear | 12 | 39 | 12 |
| motor[1], M2 | right front | 13 | 40 | 13 |
| motor[2], M3 | left rear | 21 | 41 | 21 |
| motor[3], M4 | left front | 14 | 42 | 14 |

## Runtime trace

- `Controller.cpp:197`: rate PID results go into axis `state.output[i]`; thrust
  is assigned separately at line 200. These are axis indexes, not motor indexes.
- `Output/Mixer.cpp:124`: roll/pitch/yaw/thrust become mixer sources. Yaw source
  is `Y = yawPID * (yawReverse ? +1 : -1)`.
- `Output/Mixers.h:92`: ordinary QUADX destinations are RR, FR, RL, FL. Equations
  before limiting are `T-R+P-Y`, `T-R-P+Y`, `T+R+P+Y`, `T+R-P-Y`.
  Here Y means the already sign-adjusted mixer source, not raw yaw PID output.
  With yawReverse=0, raw yaw PID therefore has signs +,-,-,+.
- `Output/Mixer.cpp:153`: contributions accumulate into `outputs[entry->dst]`.
  Collective adjustment, authority scaling and limiting keep the same indexes.
- `Output/Mixer.cpp:285`: `out[i]` is converted into `state.outputUs[i]`.
  The following loop calls `_motor->write(i, state.outputUs[i])`.
- `Output/Mixer.cpp:55`: startup attaches driver channel i to
  `config.pin[PIN_OUTPUT_0+i]`. There is no intermediate pin-order array.
- `EscDriver.h`: ESP32S3 selects `EscDriverEsp32`, four channels.
  `EscDriverEsp32.cpp:102,109,136,187`: attach/init retain i, write stores into
  `_channel[i].pulse`, and RMT TX configuration pairs GPIO with RMT channel i.
  `txDoneCallback:278`, `transmitOne:292` and analog transmission retain that
  channel. DShot RX-channel encoding selects a hardware receive bank, not a
  permutation of TX motors; ONESHOT125 uses the analog path.
- `Msp/MspProcessor.h:1351`: Configurator motor-test values populate
  `outputDisarmed[i]` in received order. The disarmed mixer copies them into
  `outputUs[i]` and the same driver channels. `MSP_MOTOR:1310` reports that order.
  `MSP_SET_MIXER_CONFIG:533` can explicitly change mixerType, not output pins.
- `Cli.h:2160` (motors command): reports configured pin and outputUs at the same
  index. A configuration edited without reboot can differ from already-attached
  driver pins: `save` does not reattach drivers. Reboot applies pin changes.
- `Blackbox/Blackbox.cpp:289`: `motor[i] = clamp(outputUs[i],1000,2000)`.
  Optional digital conversion changes units, not indexes. No motor label mismatch
  was found. Pitch-authority debug M1..M4 also reads outputUs[0..3] directly.
- `Controller.cpp:141,162,164`: FLOW modifies roll/pitch desired angles. Neither
  FLOW nor the controller writes a compensating GPIO/motor permutation.

`QUADX_1234` (`Output/Mixers.h:102`) instead uses FL, FR, RR, RL. It is a separately
selected mixer, not an automatically applied transformation. CUSTOM mixers can
also explicitly choose different destinations. Neither is active with QUADX.
Servo channel selection can route a channel to the servo driver, but is not an
implicit QUADX remap. No motor reordering utility was found in the runtime source.

## Defaults, storage and presets

`Target/Target.h:3` selects S3 before generic ESP32; platformio.ini's esp32s3
environment defines ESP32S3. Generic ESP32 defaults do not combine with S3.

`ModelConfig.h:653` copies ESPFC_OUTPUT_0..3 to PIN_OUTPUT_0..3. The constructor
already sets QUADX at line 805; no mixer change was needed. `Model.h:39` constructs
defaults, then `Model::load:281` loads storage and calls postLoad. `Espfc.cpp:11,19`
loads before serial/hardware/model/mixer initialization. postLoad and sanitize do
not rewrite motor pins. Hardware setup does not rewrite the stored pin array.

| Storage condition on a fresh boot | Result |
|---|---|
| Erased / bad magic | Constructor defaults remain |
| Unsupported version / wrong size | Constructor defaults remain |
| Exact same-target schema 1..6 | Entire saved prefix, including pins and mixer, retained; new tail gets defaults |
| Accepted schema 7 | Saved pins and mixer overwrite defaults |

See `Storage.h:53` for header validation and prefix copying. This is header/size
validation, not a checksum: a corrupt payload with accepted header is not generally
detected. Migration is not a cross-target configuration converter. No new migration,
pin sanitization or saved-config semantics were introduced.

`ModelConfig::devPreset:980` only affects optional modes/scalers/blackbox/protocol.
Its build flags are commented out in this environment. `ModelConfig::brobot:1021`
contains another map but its only startup call is commented out (`Model.h:46`).
CLI `preset brobot` and `preset micrus` only print OK (`Cli.h:1923`); they do not
call those setups. No active startup preset overwrites loaded motor pins.

Explicit CLI edits/load/reset or MSP mixer configuration can change configuration.
Reset/defaults deliberately reconstruct defaults; a previously saved OLD map is
also deliberately preserved if loaded. Neither exception means the old map can
secretly override the correctly saved map on an ordinary boot.

## Repository mapping inventory

Line references describe this audit's source; later edits may move them.

| Map, motor 0..3 | Location / context | Active for this S3 build? |
|---|---|---|
| 39,40,41,42 -> 12,13,21,14 | Target/TargetESP32s3.h:14 (changed) | Constructor defaults only; saved values take precedence |
| 39,40,41,42 | Target/TargetESP32s2.h:10 | S2 only |
| 27,25,4,12 | Target/TargetESP32.h:7 | Generic ESP32 only; outputs 4..7 disabled |
| 2,3,4,5 | Target/TargetESP32c3.h:12 | C3 only |
| 2,3,4,5 | Target/TargetRP2040.h:7 | RP2040/2350 only; outputs 4..7 disabled |
| 0,14,12,15 | Target/TargetESP8266.h:9 | ESP8266 only |
| 1,2,3,4 | Target/TargetUnitTest.h:9 | Native HAL only |
| 14,12,15,0 | ModelConfig.h:1025 brobot | Inactive function; would select GIMBAL if explicitly called |
| 21/14/12/13 | docs/IR-OBSTACLE.md:34 | Historical user wiring description, not executable |
| 5,4,40,41 | docs/pyDrone_dump.txt:184 | Example dump, not loaded automatically |
| 0,14,12,15 | docs/cli.md:119,293,383 | CLI examples, not loaded automatically |
| 15,14,12,0 | docs/cli.md:397 (swap first/fourth of preceding example) | Manual CLI example only |
| 12,13,21,14 | test/test_flow_hold/test_flow_hold.cpp:476 | Persistence fixture, not firmware setup |

The new mapping tests also deliberately contain both the corrected map and the
historical map to verify saved-value precedence. No executable default assigning
21,14,12,13 was found in the pre-change working tree. This is a current repository
audit, not a claim that no historical commit ever contained it.

## Peripheral overlaps: unresolved installed-state check

The four motor pins are distinct. However, correct motor ordering does not prove
exclusive peripheral ownership:

- S3 SPI defaults remain SCK=12, MOSI=11, MISO=13
  (`TargetESP32s3.h:64`). These overlap M1/M2 under the corrected default map.
  `Hardware.h:117` attempts SPI initialization even with I2C sensors.
  `Device/BusSPI.cpp:17` skips it if any bus pin is -1. Hardware probing precedes
  mixer attachment; later RMT attachment is not a general guarantee against use
  of overlapping peripheral pins. Do not interpret this audit as approving an
  otherwise untouched factory configuration for this aircraft.
- S3 UART2 defaults TX=18/RX=17 overlap the user's CURRENT I2C SDA=18/SCL=17 if
  that UART remains enabled on its defaults. `SerialManager.cpp:42,64` skips
  functionMask=0 or both pins=-1. Older supplied wiring documentation describes
  UART2=-1/-1, but the current full dump has not been supplied here.
- S3 I2C defaults are SDA=9/SCL=10, not GPIO21. Generic ESP32 uses SDA=21/SCL=22
  (`TargetESP32.h:59`), but that target is excluded from this S3 build. The user's
  saved SDA18/SCL17 are unchanged.
- No additional S3 target-default assignment to motor GPIO14 or GPIO21 was found.
  IR diagnostic uses GPIO9 with its own admission checks, not a motor pin.
  GPIO12/13's generic-ESP32 peripheral roles do not apply through target selection.
  Arbitrary saved pin edits can still create conflicts; motor-only CLI output
  cannot establish their absence.

Read-only commands to finish the installed-state check (no reset/save required):

```text
build_info
get mixer_type
get mixer_yaw_reverse
get pin
get serial
motors
```

Send the complete results. The already verified individual motor test establishes
the physical corners for the current wiring. A diagram alone would not. No further
flight is required to audit these settings.

## Changes and verification

Only production behavior change: TargetESP32s3.h's four constructor default pins,
39/40/41/42 -> 12/13/21/14. QUADX, FLOW, PID, I2C, SPI, protocol and saved-config
behavior were not edited. SPI/UART conflicts are reported rather than silently
changing unrelated saved or default peripheral settings.

Test support: EscDriver.h's UNIT_TEST-only stub records attached pins and written
pulses. test/all_native.ini adds test/motor_mapping_sources.py, which extracts the
four actual S3 target defines into a forced host header for this suite only.
test/test_motor_mapping/mixer_host.cpp compiles the real mixer with the existing
Windows logger adaptation; its ESC initialization hook performs no hardware work.
test_motor_mapping.cpp tests fresh defaults, rejected storage, schemas 1..7,
deliberately different saved maps, all three axis signs with both yawReverse
settings, and distinct disarmed output values through the actual mixer and driver
recording boundary.

Limits: native tests use host layout/HAL, not ESP32 EEPROM bytes or electrical RMT
emulation. The hardware driver channel-to-GPIO continuation was source-audited;
the S3 build checks compilation. None of these checks prove physical thrust or
stable flight. No extra motor remapping layer was added.

Exact files changed for this audit (earlier unrelated working-tree changes remain):

- `lib/Espfc/src/Target/TargetESP32s3.h`
- `lib/EscDriver/src/EscDriver.h` (UNIT_TEST section only)
- `test/all_native.ini`
- `test/motor_mapping_sources.py` (new)
- `test/test_motor_mapping/mixer_host.cpp` (new)
- `test/test_motor_mapping/test_motor_mapping.cpp` (new)
- `docs/MOTOR-MAPPING-AUDIT.md` (new)

Answers to the two requested questions:

1. Can old 21,14,12,13 influence runtime with correctly loaded saved 12,13,21,14?
   **No, not through any mapping fallback or hidden permutation found here.**
   An explicitly loaded different config or pin edit is a different case.
2. Can the mixer treat GPIO12/13/21/14 as corners other than RR/FR/RL/FL?
   **Not with ordinary QUADX, these pins loaded before driver initialization,
   and the verified physical wiring.** Explicitly selecting QUADX_1234/CUSTOM,
   assigning servo channels, changing wiring/configuration, or editing pins without
   reinitializing the driver invalidates those premises. Peripheral conflicts can
   disrupt signals but do not constitute a hidden corner remapping.

Verification completed:

- `pio test -c test/all_native.ini -e native`: **377/377 passed**, 17 suites,
  including all three new motor-mapping tests. Log: `.pio/motor-mapping-native.log`.
- `pio run -e esp32s3`: **SUCCESS**. RAM 257224/327680 bytes;
  flash 1064173/6553600 bytes. Log: `.pio/motor-mapping-build.log`.
- Build source identity: `275fa0f705d77fea`. Artifact:
  `.pio/build/esp32s3/firmware.bin`. Nothing flashed.
- Changed tracked source files pass `git diff --check`.
