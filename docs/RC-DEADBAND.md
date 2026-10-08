# Independent receiver deadbands

The old code discarded the yaw byte in MSP_SET_RC_DEADBAND, returned zero
for it in MSP_RC_DEADBAND, applied input.deadband to all R/P/Y commands,
and copied input.deadband into both Betaflight Blackbox header fields.

## Configuration and processing

```
set input_deadband = 5
set input_yaw_deadband = 15
save
```

`input_deadband` keeps its existing name, storage location and default (3).
`input_yaw_deadband` defaults to 3 independently. Stick Center remains
`input_mid` / MSP_RX_CONFIG.midrc. Deadband bytes are carried by
MSP_RC_DEADBAND (125) and MSP_SET_RC_DEADBAND (218), not RX_CONFIG (44).
The reply retains its five-byte layout: roll/pitch, yaw, unsupported altitude
hold zero, unsupported 3D throttle uint16 zero. Short writes are rejected
without partial changes. Generic values above 127 are rejected because its
existing persistent field is signed int8; yaw uses uint8 (0..255).
MSP_EEPROM_WRITE still uses the existing Model save path.

Input::processInputs saves the mapped receiver sample in inputRaw before
centering, range adjustment, averaging and deadband. Only the R/P/Y command
buffer receives deadband. The existing subtraction convention is retained:
inside and exactly on the threshold produces center; outside subtracts the
threshold, so the first step outside produces a one-unit command.
The MSP_RC Receiver-tab response now uses inputRaw, not processed inputUs.
Throttle, AUX processing, failsafe, mapping, rates/expo and RC smoothing
algorithms are unchanged. Existing smoothing may take time to settle after
moving from outside the deadband back to center. FLOW stick deadband is separate.

With center 1500 and 1000..2000 channel calibration, 1500/1501 roll and
1497/1499 pitch produce center with band 5. Yaw 1488/1489 produces center
with band 15; boundaries 1485/1515 are included, 1484/1516 produce -1/+1.
Other channel endpoint calibration affects the input to this existing stage.

Blackbox uses the vendored rcControlsConfig_t fields `deadband` and
`yaw_deadband` independently. They are refreshed before Blackbox updates so
a subsequent log header also sees MSP edits made without a reboot. The
vendored header writer already emits both values; no writer change is needed.

## Persistence

Do not insert a field into InputConfig: that would shift every following
saved member. The yaw byte and three reserved bytes are appended after the
schema-4 ModelConfig prefix. Schema 8 avoids reusing schema numbers 5..7
from the reverted branch. Exact same-target schemas 1..4 remain readable.
The known schema-5/6/7 lengths (v4 prefix plus 4/8/12 bytes) also load their
shared prefix; their reverted FLOW extension fields are not restored.
Old versions initialize yaw from the saved generic deadband, preserving
their previous yaw behavior. Schema 8 persists the independent value.
Unknown versions/sizes remain rejected. This is not cross-target migration.

## Verification

New test_rc_deadband covers independent axes, inclusive boundaries, disabled
yaw deadband, unchanged throttle/AUX, actual production processInputs with
raw preservation and a non-default center, MSP payload round trip and malformed
messages, EEPROM save/load and schemas 1..7 migration. The host adapter compiles
the processing bodies extracted from Input.cpp; it does not duplicate their
algorithm. Existing schema assertions are updated to 8.

The native harness now selects suites with PlatformIO's PIOTEST_RUNNING_NAME,
adds Unity's include path for adapters, and matches GCC packed bitfield layout
on Windows. These repairs affect host tests only.

Commands used: `pio test -c test/all_native.ini -e native` and
`pio run -e esp32s3`. Logs: `.pio/rc-deadband-tests.log` and
`.pio/rc-deadband-build.log`. No firmware was flashed and no aircraft settings
were applied.

Final result: 316/316 native tests passed across 15 suites (six new deadband
tests). ESP32-S3 build succeeded: RAM 199432/327680 bytes, flash
1027641/6553600 bytes.

Changed files for this task (on top of the existing rollback):

- lib/Espfc/src/ModelConfig.h, Storage.h: append-only yaw setting and migration.
- lib/Espfc/src/Control/RcDeadband.h, Input.cpp: independent command deadbands.
- lib/Espfc/src/Cli.h, Msp/MspProcessor.h: CLI, MSP deadband and raw RC reply.
- lib/Espfc/src/Blackbox/Blackbox.cpp: independent header configuration fields.
- test/test_rc_deadband/test_rc_deadband.cpp, test/rc_deadband_sources.py:
  new regression tests and actual receiver-method host adapter.
- test/all_native.ini, test/all_native_sources.py: host test wiring/repairs.
- test/test_flow_hold/test_flow_hold.cpp and
  test/test_height_estimator/test_height_estimator.cpp: schema expectations.
- docs/RC-DEADBAND.md: trace, behavior, commands and validation.
