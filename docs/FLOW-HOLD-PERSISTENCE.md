# Persistent FLOW HOLD V2 settings

Current firmware also appends the version-3 velocity settings block; see [FLOW-VELOCITY-HOLD.md](FLOW-VELOCITY-HOLD.md). The version-2 layout below documents the preserved migration prefix. The current S3 payload is 1232 bytes.

All 14 FLOW HOLD settings use the existing ESP-FC EEPROM configuration block.
Fresh/default configurations still have enable=0, both gains=0, both deadbands=0,
both LPFs=3 Hz, both angle limits=1 degree, swap/inversions=0, stick deadband=0.05,
and sample timeout=120 ms. User-tested settings are not firmware defaults.

## Save/load path

Existing ordinary CLI parameters point into ModelConfig and are updated by the
CLI parameter table. The `save` command calls Model::save(), which invokes
preSave(), then Storage::write(config). Storage writes magic, format version,
16-bit payload size and the ModelConfig bytes into the existing 2048-byte EEPROM
backend, then calls EEPROM.commit(). At boot Espfc::load calls Model::load before
hardware initialization; Storage::load validates the header and restores config,
then Model::postLoad restores runtime working state.

FLOW HOLD retains its strictly validated CLI setters and serial-task working copy.
Model::preSave copies its FlowHoldSettings base into the appended
ModelConfig::flowHold member. Model::postLoad validates and copies these settings
back, incrementing the runtime revision so consumers restart cleanly. This follows
the existing preSave/postLoad pattern used for runtime sensor calibration. The
existing `flow_hold_lpf_hz` alias shares the persisted X LPF field.

The standard Storage codec is shared between the production EEPROM backend and
a memory-backed host test. There is no separate EEPROM address range, namespace,
file, or ad-hoc per-setting store for FLOW HOLD.

## Format and backwards compatibility

The storage version changes from 1 to 2. On the current ESP32-S3 target,
ModelConfig grows from **1092 to 1148 bytes** (+56 bytes). Including the existing
four-byte header, the new record uses **1152 of 2048 bytes**. Layout assertions
verify the appended block and account for header space in the capacity check.

The old implementation rejected every size/version mismatch and offered no
migration. The new loader accepts either:

- Version 2 with the exact current target's ModelConfig size.
- Version 1 with the exact preceding layout size (offset of the appended flowHold
  block). All old config bytes are restored without moving or reinterpreting
  existing fields. Only new FLOW HOLD fields receive safe disabled defaults.

Loading an old record does not automatically write EEPROM. The next normal save
writes version 2. Invalid magic, unknown versions and other sizes are rejected
through the existing validation/error result path. This supports the immediately
previous layout for the same target, not arbitrary historical or cross-board
layouts. Older firmware cannot read a version-2 record; downgrading retains its
existing version-rejection behavior.

Nonfinite/out-of-range FLOW HOLD settings loaded from storage reset that settings
block to disabled defaults while retaining other valid configuration fields.

## What remains temporary

No runtime revision, flow bias, calibration samples, filter history, preview,
capture buffers, or active/inactive flags are stored. The persisted enable flag
is user configuration, not a claim that control is currently active.

**Optical-flow bias_x/bias_y were not persistent before and remain nonpersistent.**
They belong to Model::motion, not ModelConfig. After reboot, biasCalibrated is
false, so FLOW HOLD continues to require a new successful calibration before it
can apply offsets, even when enable=1 was saved. Startup now performs this
calibration automatically, once per boot; see
[FLOW-STARTUP-CALIBRATION.md](FLOW-STARTUP-CALIBRATION.md). Keep the aircraft
stationary until calibration succeeds. Bias remains runtime-only.

## Manual persistence verification

With propellers removed and the craft disarmed, enter these user-tested values:

```text
set flow_hold_enable 1
set flow_hold_kp_x 0.005
set flow_hold_kp_y 0.005
set flow_hold_deadband_x 50
set flow_hold_deadband_y 75
set flow_hold_lpf_hz_x 3
set flow_hold_lpf_hz_y 3
set flow_hold_max_roll_deg 1
set flow_hold_max_pitch_deg 1
set flow_hold_swap_xy 0
set flow_hold_invert_x 0
set flow_hold_invert_y 1
set flow_hold_stick_deadband 0.05
set flow_hold_sample_timeout_ms 120
save
reboot
```

Reconnect to CLI, then run:

```text
get flow_hold_
```

All 14 values above should be restored. The alias `flow_hold_lpf_hz` should also
show 3. Float printing may show small binary representation differences around
0.005 and 0.05. `flow_calibration_status` starts invalid after reboot and becomes valid once
automatic startup calibration succeeds. This procedure verifies persistence, not readiness
to fly. To retain a disabled configuration afterward, set flow_hold_enable 0 and
save again.

## Files changed

- `lib/Espfc/src/Control/FlowHold.h`: separates serializable settings from runtime
  revision and provides settings validation.
- `lib/Espfc/src/ModelConfig.h`: appends the settings block.
- `lib/Espfc/src/Model.h`: default reset and preSave/postLoad integration; shared
  save path for the production backend and tests.
- `lib/Espfc/src/Storage.h`: version-2 codec, exact version-1 migration and shared
  EEPROM/memory-backend implementation.
- `test/test_flow_hold/test_flow_hold.cpp`: save/commit/power-cycle/load tests,
  all-setting round trips, safe defaults, migration, invalid headers/settings and
  runtime-bias/revision exclusion.
- `docs/FLOW-HOLD-V2.md` and this guide: current persistence behavior and procedure.

## Validation

`pio test -c test/imu.ini -e native`: 119/119 passed, including all 48 FLOW HOLD
tests (six new persistence/migration tests). Tests use the production byte codec
and Model save hooks with an EEPROM backend that distinguishes staged from
committed bytes across simulated power cycles.

`pio run -e esp32s3`: successful. Flash 960,201 / 6,553,600 bytes (14.7%); RAM
91,816 / 327,680 bytes (28.0%). No firmware was flashed. Logs are
`.pio/flow-persistence-tests.log` and `.pio/flow-persistence-s3-build.log`.
