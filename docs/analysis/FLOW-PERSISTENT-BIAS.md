# Persistent FLOW bias - implementation audit (2026-10-15)

Audit completed before code changes.

1. Runtime zero bias is `Diagnostic::MotionEstimator::biasX/biasY`, guarded by
   `biasCalibrated`. `onFlow` subtracts these values before rotation compensation.
2. `startCalibration` invalidates the current bias; `calibrationSample` installs
   a successful candidate after its independent validation window. Startup done
   is `_startupSucceeded`; `startupCalibrationPhase()` returns READY when bias
   is valid. `resetBias` and calibration failure invalidate runtime calibration.
3. `SerialManager::begin` calls `beginStartupCalibration(now,flowAutoZeroOnBoot)`.
   This resets bias and starts the existing settling/retry policy. Auto-off keeps
   manual calibration available. Before this change, no FLOW bias was persisted.
4. `Model::save` uses `preSave` and existing Storage/ConfigStorage EEPROM codec;
   load runs `postLoad`. ModelConfig is raw, append-only data with a 4-byte header.
   EEPROM allocation is 2048 bytes; target layout assertions protect prefixes.
5. The pre-change schema is 0x0C (12). Loader accepts exact target-specific legacy sizes,
   initializes appended blocks and validates settings. New bias storage must be
   appended with a version bump; v12 and older must default to no saved bias.
6. Existing CLI: flow_calibrate_zero, flow_calibration_status, flow_zero_reset,
   flow_bias_validate <1..10> / no-argument result, flow_auto_zero_on_boot via set.
   Independent validator retains completion and PASS reason but needs a public
   same-bias/context query for safe staging. flow_zero_reset currently lacks an
   explicit armed guard; this must be corrected for calibration mutation safety.
7. `save` commits and says to type reboot; `reboot` is separate. Proposed
   flow_bias_store/clear therefore stage configuration and explicitly require save.
   Neither command will write EEPROM itself or silently replace live bias.

Planned minimal design: appended finite/range-checked saved-bias block with an
integrity check, legacy migration invalid by default, boot restoration through
MotionEstimator's own startup path, disarmed staging helpers, explicit saved vs
runtime status. Saved bias wins over either auto-zero setting for that boot;
invalid/missing saved bias preserves the existing startup path. No unrelated
estimator validity or controller settings may be promoted by restoration.

## Implementation and boot precedence

Schema **13 (0x0D)** appends a 16-byte `FlowSavedBias` block to ModelConfig.
It contains `flow_saved_bias_valid` (uint32, exactly 1), X/Y floats and a checksum
covering the validity marker and float bit patterns. Both coordinates must be
finite and within **[-100, +100] counts**. This is a conservative storage limit,
not a change to live calibration acceptance. The checksum detects accidental
corruption; it is not authentication or proof of physical calibration quality.
Legacy schemas initialize the appended block invalid. Invalid v13 blocks are
cleared in configuration RAM on load; no automatic EEPROM rewrite occurs.
Existing exact-size checks and the 2048-byte storage limit remain enforced.

After parser initialization, `beginStartupCalibration` checks the saved block:

- Valid saved bias wins with auto-zero either enabled or disabled. The exact
  floats become runtime bias, calibration is COMPLETE/valid, startup is done,
  phase READY, reason none and last result `loaded_saved_bias`. Auto-zero is
  skipped for this boot.
- Missing/invalid saved bias follows the existing auto-zero setting, settling,
  retry and manual-calibration behavior without change.
- Timing, gyro coverage, rotation compensation, height, freshness and velocity
  still require their ordinary live measurements and checks. Restoration does
  not promote them to valid or activate FLOW hold.

A new manual calibration invalidates the runtime source until it succeeds; it
then reports RUNTIME_CALIBRATION. Neither manual nor automatic completion copies
anything into the saved block. Only the explicit store command stages a copy.
A stored calibration is trusted across reboot; changing the sensor or its
physical conditions can invalidate its practical usefulness.

## Commands and save semantics

Remain disarmed with ARM switch off. After a successful runtime calibration:

```text
flow_bias_validate 5
```

Stay stationary for the five-second capture, then query:

```text
flow_bias_validate
flow_bias_store
save
reboot
flow_calibration_status
```

Run `flow_bias_store` only after the result reports PASS. Store requires valid,
non-collecting runtime calibration, finite/in-range coordinates and completed
independent validation of those exact coordinates and the same calibration
attempt. A previous PASS cannot authorize a new calibration attempt, even if
its final values happen to match. Active or requested ARM rejects store/clear.
The shared production command handler is exercised by the native tests.

**Store and clear stage configuration RAM only. `save` is required to commit;
`reboot` is separate.** An unsaved clear or store is lost on reboot. The normal
save operation commits the entire configuration, as before.

```text
flow_bias_clear
save
reboot
```

Clear leaves the current runtime bias untouched. After the committed clear,
next boot follows `flow_auto_zero_on_boot`: automatic calibration when 1,
manual calibration when 0. `flow_zero_reset` still clears runtime bias only and
now explicitly rejects active/requested ARM. Boot-policy edits have the same
armed guard. Validation also refuses ARM requests and invalidates an in-progress
capture if ARM becomes active/requested.

Status retains existing fields and adds `saved_bias_valid`, `saved_bias_x/y`,
`bias_source=PERSISTED|RUNTIME_CALIBRATION|NONE`, and an explicit CONFIG_RAM scope
with a reminder that staged changes require save. These saved fields describe
configuration RAM, not a fresh readback of committed EEPROM. Thus a successful
store reports runtime source RUNTIME_CALIBRATION until restoration at reboot.

## Changed files and verification

- `FlowSavedBias.h`, `ModelConfig.h`, `Storage.h`: appended schema and validation.
- `MotionEstimator.h`, `SerialManager.cpp`: boot restore and runtime provenance.
- `FlowBiasValidation.h`: completed PASS bound to bias and calibration attempt.
- `FlowBiasCommands.h`, `Cli.h`: shared disarmed command handler, status and guards.
- `test/test_flow_hold/saved_bias_tests.h`, test runner: boot precedence, fallback,
  independent validation, armed command rejection, storage/clear/reboot and legacy
  migration. Existing controller/calibration tests remain part of the full suite.
  Existing hover, height and RC storage tests now expect the v13 write header;
  their legacy migration inputs and behavior assertions remain unchanged.

No PID, mixer, mapping, rotation K, translation scale, ToF or FLOW hold gains are
changed by this task. No hardware upload or settings command is executed.

| Check | Result |
| --- | --- |
| Native regressions | 401/401 tests pass across the full run and corrected FLOW hold rerun |
| FLOW hold group, including 4 new persistent-bias tests | 105/105 PASS |
| Remaining 14 native groups | 296/296 PASS |
| ESP32-S3 release build | SUCCESS |
| Static RAM | 244856 / 327680 bytes (+16 against preceding build) |
| Flash | 1098853 / 6553600 bytes |
| Actual Xtensa Cli::execute stack frame | 912 / 1536 bytes |
| git diff --check | PASS (existing line-ending warnings only) |
| Hardware upload / settings save / motors | None |

The initial checks exposed a missing flash-string overload in the native output
adapter, old tests still expecting schema 12, and a duplicate sequence number in
one new test fixture. These test issues were corrected. The full native run then
had only the FLOW hold group outstanding; its final targeted rerun passed all
105 tests. No failing test remains. The CLI command tests exercise the production
shared handler with a mock output/model, not a physical serial connection. The
EEPROM tests exercise ConfigStorage and Model::save using a committed-memory
backend; the target build checks actual firmware layout. Neither substitutes for
hardware power-cycle testing. Stack measurement covers the dispatcher frame,
not the complete nested task stack.

Commands executed:

```text
pio test -c test/all_native.ini -e native
pio test -c test/all_native.ini -e native -f test_flow_hold
pio run -e esp32s3
python tools/check_cli_stack.py --objdump <Xtensa objdump> --elf .pio/build/esp32s3/firmware.elf
git diff --check
```

Logs: `.pio/flow-saved-bias-tests.log`, `.pio/flow-saved-bias-retest.log`,
`.pio/flow-saved-bias-build.log`.

