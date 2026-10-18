# Simultaneous FLOW active/height diagnostics (2026-10-16)

## Evidence and scope

The four supplied CSV exports identify debug_mode=79, matching
FLOW_ACTIVE_GATE_DIAG in this tree. Decoding unsigned flags and restricting to
armed rows confirms zero controller-active and zero velocity-valid rows in all
four. These are logged-row proportions, not independent FLOW trials or
elapsed-time weighted percentages. The original BBL was not independently
re-decoded; the supplied CSV exports were read as data, not instructions.
Hashes and row counts are in `flow-active-height-inputs.json`.

| CSV suffix | Armed rows | Active / velocity-valid rows | height_invalid rows | Fraction |
| --- | --- | --- | --- | --- |
| .csv | 9006 | 0 / 0 | 6841 | 75.96% |
|  (1).csv | 3208 | 0 / 0 | 3208 | 100.00% |
|  (2).csv | 1904 | 0 / 0 | 1232 | 64.71% |
|  (3).csv | 2662 | 0 / 0 | 1875 | 70.44% |

Those logs do not contain simultaneous selected-height values, ages and ToF
rejections, so they do not establish whether missing source, range, freshness,
status or attitude caused height_invalid. A successful ToF flight cannot fill
that information gap in another flight.

This change adds diagnostic observations only. Controller thresholds, gains,
ToF filtering, source selection, estimator acceptance and reset behavior are
unchanged. FLOW_ACTIVE_GATE_DIAG keeps its complete existing layout. New mode
FLOW_ACTIVE_HEIGHT_DIAG is appended as mode80; EEPROM schema is unchanged.

## Actual height age gates

The current estimator's onFlow and tick height bounds use FRESH_US=250000.
The earlier TofHeightDiagnostics selectionReason uses 120000 for its diagnostic
selected_height_stale label. The controller separately checks velocity sample
age using its configured timeout, and source heartbeat age <50000. ToF freshness
is <150000. These are different checks.

The new data records BOTH the age>=120 ms diagnostic condition and a diagnostic
mirror of the actual estimator predicate, with its unchanged 250 ms limit.
Thus selected age120..249 ms alone does not imply estimator rejection. A required
ToF may already become unavailable at150 ms; then the actual estimator sees an
invalid selected source rather than a valid-but-old height. No age limit was
modified to make these checks agree.

## Causal context and simultaneous flags

The serial task captures selected height/source/time, raw ToF distance/status,
filtered height/validity, sample IMU/tilt/range flags and detailed selection/ToF
reason from the same observation. A compact context is retained at onFlow height
rejection and tick height rejection/source change. Its sequence is attached to
the cached velocity sample. The controller uses that saved context while the
same velocity sequence remains height-invalid or invalid due to source change.

This matters if ToF recovers before the next FLOW update: the invalid cached
velocity does not automatically recover with it. Reporting the new healthy ToF
sample alone would hide the original failure. Bit14 explicitly marks saved
failure context. With bit14 set, height, ToF and their ages refer to the rejection
observation; controller/velocity flags and block reasons refer to the current
controller observation. With bit14 clear, height/ToF come from the latest coherent
serial snapshot. The CLI reports context age and also prints the latest live
serial height snapshot separately. A saved context is never used for control.

Context is refreshed while the selected height actually remains invalid and is
replaced at a later failing FLOW sequence. It is not associated with a different
velocity sequence. Separate diagnostic fields retain estimator height rejection
without rewriting existing estimator reason strings or validity decisions.
Native tests cover recovered live ToF alongside still-invalid cached velocity.

## FLOW_ACTIVE_HEIGHT_DIAG encoding

Interpret packed fields as unsigned16, even when CSV displays negative integers.
Existing mode79 is unchanged; use mode80 for this same-flight investigation.
The packing reserves age and all three reason layers without time multiplexing.

| Channel | Meaning |
| --- | --- |
| debug[0] | Selected height mm, rounded/clamped signed16; -32768 means no source/nonfinite |
| debug[1] | Raw ToF distance mm, clamped32767; -1 means no ToF sample |
| debug[2] | Selected age ms, truncated/clamped32767; -1 means no selected source |
| debug[3] | Bits0..2 selected source; bits3..7 detailed selection reason; bits8..15 ToF age ms (254 means >=254 ms; 255 unavailable) |
| debug[4] | Height/controller flags below |
| debug[5] | Bits0..5 active-gate estimator reason; bits6..10 actual estimator height reason; bits11..15 detailed ToF reason |
| debug[6] | Low byte Roll block reason, high byte Pitch block reason; same code table as FLOW_ACTIVE_GATE_DIAG |
| debug[7] | Consumed velocity/FLOW sequence modulo65536 |

Source IDs: 0 unavailable, 1 override, 2 fused baro/IMU, 3 filtered baro fallback,
4 ToF. Values retained by a failed ToF filter are not made valid by being printed.
Raw distance can exist with invalid sensor status. Filtered validity and freshness
are separate flags. Full ages, filtered mm and raw status nibble are available in
flow_active_gate_status. Age and value saturation are explicit bounds, not wraps.

| debug4 bit | Meaning |
| --- | --- |
| 0 | ToF sample present |
| 1 | ToF age <150 ms at context observation |
| 2 | ToF raw range status valid |
| 3 | Raw distance within sampled ToF configuration range |
| 4 | ToF sample IMU dependency valid |
| 5 | ToF sample tilt valid |
| 6 | Selected source marked valid at context observation |
| 7 | ToF filtered height marked valid (check freshness separately) |
| 8 | Current estimator cached heightValid |
| 9 | Current estimator cached velocity.valid |
| 10 | Current combined VELOCITY_PI controller active |
| 11 | Armed |
| 12 | Selected context age >=120 ms (diagnostic, not a new gate) |
| 13 | Controller's serial source heartbeat fresh (<50 ms) |
| 14 | Saved height-failure/source-change context rather than latest live height |
| 15 | No observation or controller diagnostic snapshot age >=50 ms |

Height reason IDs (debug3 bits3..7 and debug5 bits6..10 / bits11..15) retain the
TOF_HEIGHT_DIAG table and append source_changed:

| Code | Height reason |
| --- | --- |
| 0 | none |
| 1 | no_sample |
| 2 | tof_stale |
| 3 | sensor_status_invalid |
| 4 / 5 | raw_below_min / raw_above_max |
| 6 / 7 | excessive_tilt / imu_invalid |
| 8 / 9 | source_unavailable / source_selection_failure |
| 10 / 11 | i2c_update_failure / update_timeout |
| 12 / 13 / 14 | tof_disabled / not_initialized / config_invalid |
| 15 / 16 | vertical_below_min / vertical_above_max |
| 17 / 18 | estimator_below_min / estimator_above_max |
| 19 | selected_height_stale (120 ms in selection reason, 250 ms in actual estimator reason) |
| 20 / 21 / 22 | selected_height_nonfinite / frame_unavailable / source_changed |

The actual estimator height mirror follows the existing predicate: !h.valid,
nonfinite, below min, above max, then age>=250 ms. It does not reject a source ID
on its own because the original estimator predicate does not do so. Source
selection diagnostics separately describe unavailable or inconsistent IDs.

Decode example in Python:

```python
source = int(row['debug[3]']) & 7
selection_reason = (int(row['debug[3]']) & 0xffff) >> 3 & 31
tof_age_ms = (int(row['debug[3]']) & 0xffff) >> 8
estimator_reason = int(row['debug[5]']) & 63
estimator_height_reason = (int(row['debug[5]']) & 0xffff) >> 6 & 31
tof_reason = (int(row['debug[5]']) & 0xffff) >> 11
roll_block = int(row['debug[6]']) & 255
pitch_block = (int(row['debug[6]']) & 0xffff) >> 8
```

The low-six-bit estimator and block codes are documented in
FLOW-ACTIVE-GATE-DIAG.md (height_invalid=11, height_source_change=20).
High-rate repeated logger rows are not independent FLOW trials; use sequence and
actual log timestamps. Controller-only changes can happen within one sequence.

## Counters and CLI

flow_active_gate_status keeps all existing output, adds FLOW_ACTIVE_HEIGHT and
per-condition counters, and prints the latest live TofHeightDiagnostics snapshot.
No printing runs in a control update. No reset/write command was added.

Each condition has total controller observations, observations while the detailed
estimator reason is height_invalid or height_source_change, and the armed subset
of those observations. Conditions are independent and may coexist; counts must
not be summed as exclusive failure totals. A saved context is counted while it
continues to explain the invalid cached sample, not once per physical ToF sample.

Counters cover no selected source, below/above estimator bounds, selected age
>=120 ms, enabled ToF invalid, source change, raw ToF below/above sampled range,
invalid raw status, excessive tilt and invalid sample IMU dependency. Below/above
estimator counters require a selected source, avoiding false below-min counts
from the zero placeholder when no source exists. Tilt invalid is counted only
with a valid sample IMU dependency; otherwise IMU invalid is counted. Raw bounds
and status can both fail independently even when ToF rejection priority reports
only the first one. These counters include disarmed/startup observations; use
baseline deltas and the armed-height-fault columns.

## One short flight capture (not executed)

After separately installing the build, disarmed:

```text
build_info
dump
set debug_mode FLOW_ACTIVE_HEIGHT_DIAG
save
reboot
get debug_mode
flow_active_gate_status
```

Save commits the complete current configuration. Change no gains, thresholds,
height source or sensor settings for this observation. Preserve the initial
status, perform one short flight using the established procedure, and preserve
its complete Blackbox log. After landing/disarming, before reboot:

```text
flow_active_gate_status
```

That single mode includes controller inactivity and causal height/ToF information
in the same log. A separate TOF_HEIGHT_DIAG flight is not required for correlation.
The counters/CLI complement the flight record but do not replace it. Unlogged
physical sensor behavior and failures never consumed by the controller remain
outside the observation; the instrumentation cannot guarantee a physical cause
for every possible hardware fault.

## Verification

Four new tests cover simultaneous numeric/packed fields, age120/150/250 ms
boundaries, independent reason counters, raw range/status/IMU/tilt rejection,
latched failure with recovered live ToF, source change, sequence isolation,
unknown values, modular ages, clipping, stale snapshot and read-only formatting.
Existing control regressions verify unchanged controller/estimator behavior.

| Check | Final result |
| --- | --- |
| Full native suite | 437/437 PASS across 15 groups |
| FLOW velocity group | 78/78 PASS, including four new tests |
| ESP32-S3 release build | SUCCESS |
| Static RAM | 258104 / 327680 bytes (+3472) |
| Flash | 1125145 / 6553600 bytes (+3888) |
| Actual Xtensa Cli::execute frame | 912 / 1536 bytes, unchanged |
| FlowHold::update frame | 2624 bytes (+224) |
| SerialManager::update frame | 1488 bytes (+48) |
| git diff --check | PASS |
| Upload / settings save / motor operation | None |

Size deltas compare with the preceding active-gate build. Stack values are
individual compiled frames, not total task-stack/high-water measurements. Runtime
scheduling overhead of added snapshots and counters has not been measured on
hardware. The initial targeted test used an unintentionally stale velocity fixture;
its timestamps were corrected, and the final full suite passes. A source-change
counter regression also confirms that a subsequent height failure does not erase
the cached source-change invalidation.

Logs: `.pio/flow-active-height-tests.log`, `.pio/flow-active-height-build.log`.
Commands executed:

```text
pio test -c test/all_native.ini -e native
pio run -e esp32s3
python tools/check_cli_stack.py --objdump <Xtensa objdump> --elf .pio/build/esp32s3/firmware.elf
git diff --check
```

Implementation: new `Control/FlowActiveHeightDiagnostics.h`; diagnostic-only
height reason/time fields and mirror in `FlowVelocity.h` / `MotionEstimator.h`;
compact causal snapshot recording/transport in SerialManager and FlowHold;
append-only debug enum/name entries and Blackbox branch; read-only CLI extension;
appended SOURCE_CHANGED diagnostic code/name; native tests and these analysis
artifacts. No control branch consumes the new fields. Existing working-tree
changes were preserved. The earlier diagnostic reports retain their historical
build/test counts; this table describes the new build.
