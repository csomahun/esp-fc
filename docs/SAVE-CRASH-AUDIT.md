# ESP32-S3 bare-save crash audit

## What is established, and what is not

A real stack-footprint regression was found and fixed. Before the fix the Xtensa
`Cli::execute` prologue was `entry a1,0x1440`: **5184 bytes for EVERY command**,
including bare save. The new FLOW_HOLD status branch introduced a local4096-byte
row plus a telemetry copy into the shared dispatcher. Other branches also used
large local formatting arrays. C++ branch scope does not defer allocation of the
function's compiler-generated stack frame until that branch executes.

After replacing command-local row arrays with per-Cli scratch storage the actual
prologue is `entry a1,0x500`: **1280 bytes**. This restores3904 bytes of stack
headroom while retaining all commands and diagnostics. No task-stack increase,
save bypass, feature disable, motor/PID/mixer change was used.

This is a verified code defect and strong explanation for a bare-save failure on
the deeper NVS call path. **It is not a hardware reproduction of the supplied panic.**
The exact faulting instruction, last successful hardware SAVE stage and the claim
that this particular panic is eliminated remain unverified until hardware testing.
No physical save/reboot or flash was performed. Native save tests cannot prove an
ESP32 RTOS stack bound. Clean rebuilding cannot eliminate a deterministic large
stack frame generated from unchanged source.

## Call chain

`gyroTask` (src/main.cpp,8192-byte stack) → Espfc::update → SerialManager::update →
Cli::process (character buffering) → parse/execute → save branch → Model::save() →
Model::save(Store&) → preSave() → Storage::write → ConfigStorage::write →
EEPROM.write for header and config bytes → EEPROMClass::commit → nvs_set_blob.

preSave copies FLOW settings and current sensor-calibration values into ModelConfig.
ConfigStorage serializes the existing object bytes; no new large serialization
buffer is allocated. The actual framework used here is
framework-arduinoespressif32@3.20014.231204. Its EEPROM::commit calls nvs_set_blob,
not an additional nvs_commit in this function. Existing commit-return handling
was not changed by this stack fix.

Save replies `# Saved, type reboot to apply changes`. **Save does not reboot.**
The separate reboot/exit branch invokes Hardware::restart, stops drivers, waits
100ms and calls targetReset. Thus the user's reboot after save was abnormal.

The inspected SerialManager::update frame is928 bytes, in addition to CLI and
caller/NVS frames. The firmware's two application tasks each have8192 bytes;
the CLI runs in the gyro/serial task, not the other controller task.

## ELF and corrupted backtrace

Requested ELF SHA prefix:054093dbdbb88db1. No matching ELF was found in the workspace
or the Downloads ELF search. The pre-fix local ELF SHA256 was
3547e4e5e22e4d0ecbb0950fc6916bfb34a1d3642f42378a36fa8111ed2616d5.
It was retained as `.pio/save-crash-before.elf` before clean-building.
Its disassembly is `.pio/save-before-disassembly.txt`.

addr2line on that nonmatching ELF reports `?? ??:0` for both0x80387064 and0xfffffffe.
Neither may be assigned a save/config source line. The supplied line is a PC:SP
pair (`0xfffffffe:0x80387064`), not two trustworthy PCs; it is explicitly CORRUPTED.
0x80387064 is not a valid executable location in this inspected ELF. Do not mask
address bits and pretend the resulting symbol is the original fault site.
The matching ELF and complete panic/register output are still needed.

## Layout and corruption review

Target DWARF confirms sizeof(ModelConfig)=1288, flowAutoZeroOnBoot offset1284.
Immediately preceding schema9 prefix size=1284; schema10 appended one int32.
Earlier fields did not move. Header4 + payload1288 =1292 bytes, within the2048-byte
EEPROM RAM image/NVS blob. ModelConfig now additionally has a compile-time
is_trivially_copyable assertion, alongside standard-layout, append-only-offset and
storage-capacity assertions. Accepted old schemas use existing exact-size migration.
Runtime FLOW telemetry, calibration state and pointer-valued reason strings are
NOT serialized as ModelConfig.

Reviewed diagnostic array loops write0..7; motor fields use i<4 and i+4; both enum
lists include70/71 before DEBUG_COUNT. Unknown rejection codes are bounded before
packing. Diagnostic reason pointers refer to static strings, not local buffers.
Mailbox snapshots copy values. No dynamic calibration array was introduced: the
calibrator uses scalar running mean/M2. The recent formatting/storage/debug paths
did not reveal an additional out-of-bounds write. This is a scoped code review,
not a proof that all historical firmware code is memory-safe.

CLI scratch is4096 bytes owned by the long-lived Cli object, used synchronously
only by its serial-task command dispatcher. Buffered output copies bytes before
scratch reuse. ISR/controller code does not use it. This adds4096 bytes of static
RAM instead of putting the large row on every command's stack.

## History / isolation

Recent auto-zero and diagnostics changes are uncommitted on top of fdbd120.
Git therefore has no commit boundary for each of those feature groups, nor a
hardware-confirmed last-good save revision in this session. A meaningful hardware
git-bisect pass/fail oracle is unavailable. No commit was falsely labeled good/bad,
and no user changes were discarded. The local before/after ELF comparison isolates
the dispatcher-frame reduction; it is not presented as a completed hardware bisect.

## Optional stage markers

SaveTrace.h enables ROM-UART markers with `-DESPFC_SAVE_TRACE_ENABLED` on ESP32.
There is no CLI-buffer recursion, dynamic allocation or formatting buffer.
Normal firmware compiles markers out. Marker order:

```text
CLI enter / before model save
before preSave
after preSave / before storage write
before serialization / EEPROM writes
after EEPROM writes / before commit
after commit
after storage write
CLI after model save / before reply
```

Each has SAVE prefix and task stack high-watermark. These are ROM console output,
not guaranteed routed to the selected CLI port. Use the console receiving boot/panic
messages. There is no before-reboot marker on save because it never calls reboot.
The last successful hardware marker is **unknown**, not inferred from native tests.

Normal firmware: `.pio/build/esp32s3/firmware.bin`.
Separately compiled trace firmware: `.pio/save-trace-build/esp32s3/firmware.bin`.
Both built without upload. Temporary trace configuration is `.pio/save-trace.ini`.

## Regression checks and results

- Full native suite **347/347 passed**, `.pio/save-fix-tests.log`.
- Added save/load scenarios: default, read-only config access, MOTOR_ALLOCATION,
  FLOW_HOLD, two consecutive saves, calibration present, diagnostics initialized.
  They exercise production Model::save(Store&) and bounded EEPROM codec, commit
  counts and simulated power-cycle reload; runtime bias is not persisted.
- These are NOT literal end-to-end Arduino CLI/NVS tests: native UNIT_TEST save
  normally bypasses the physical backend. Actual A–G command sequences remain
  hardware acceptance tests. This limitation is explicit rather than hidden.
- Added tools/check_cli_stack.py: pre-fix ELF fails1536-byte dispatcher budget;
  fixed ELF passes at1280. This guards this regression, not the full RTOS call tree.
- Clean ESP32-S3 build **SUCCESS**, `.pio/save-fix-clean.log`, `.pio/save-fix-build.log`.
  RAM212320/327680; flash1036305/6553600. Existing vendored const-qualifier and
  Arduino UART return warnings remain; no new-code warning was found.
- Optional marker build **SUCCESS**, `.pio/save-trace-build.log`.
- ASan/UBSan probe failed to link: installed MinGW lacks libasan/libubsan.
  See `.pio/save-sanitizer-probe.log`; no sanitizer-clean result is claimed.

Files for this fix: Cli.h, Model.h, Storage.h, new SaveTrace.h,
test/test_flow_hold/test_flow_hold.cpp, tools/check_cli_stack.py and this report.
Earlier uncommitted feature files remain intact.

## Hardware acceptance, user performed

With props removed, manually install the chosen build. Test bare save twice first;
then read debug_mode/save, MOTOR_ALLOCATION/save, FLOW_HOLD/save, calibration then
save, and flow_hold_status then save. Confirm each Saved reply without panic.
Use explicit reboot and verify get debug_mode and get flow_auto_zero_on_boot
persist. If anything fails, send the full boot/panic log and last SAVE marker,
plus that build's exact ELF. Do not regard successful host tests as flight clearance.
