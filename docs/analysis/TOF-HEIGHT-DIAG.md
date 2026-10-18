# Live ToF / hover-height audit (2026-10-16)

## Audit before implementation

No flight log was supplied in this task. The reported powered-flight failures
are the motivation; this audit cannot yet assign their physical cause.

`TofDevice::begin` probes 0x29/model register 0xc0, initializes VL53L0X,
sets 33000 us measurement budget and 40 ms continuous period. Runtime update
is a three-visit state machine: ready register 0x13 (polled no faster than
5 ms), 12-byte result from 0x14, then interrupt clear at 0x0b. Distance is
result bytes 10/11, big endian mm; raw device status is (byte0 >> 3) & 15.
Only raw device status 11 is accepted by this implementation. It is not the
ST PAL/API RangeStatus enum. The exact physical cause of other raw codes is
not decoded here; the raw code is preserved, without guessing signal/ambient
quality from it. There is no sensor exposure timestamp. The host timestamp
is the update entry time of the successful clear visit, not conversion time.

`TofFilter::sample` rejects disabled/uninitialized, status !=11, invalid
configuration or raw distance outside configured bounds, unavailable/nonfinite
IMU attitude, either abs roll or pitch above maxTilt, then tilt-compensated
height outside bounds. Compensation is distance*cos(roll)*cos(pitch).
Accepted height is PT1 filtered; rejected samples invalidate immediately and
reset priming. No grace interval masks a single bad status/IMU sample.
The IMU mailbox must be valid and its accel-derived timestamp <50 ms old at
the clear visit. Attitude is a host observation, not exposure-synchronized.
Default ToF bounds are 0.05..1.5 m, maxTilt20 degrees; actual saved settings
must be recorded. Invalid samples still advance timestamp and sequence.

`TofState::fresh` requires valid AND age<150000 us. Thus a young invalid sample
is not usable, even if its acquisition timestamp is fresh. No accepted result
for 150 ms produces TIMEOUT; an I2C read/write failure sets BUS and latches
initialized=false until reboot. Transactions already expose duration/max/count;
global I2C errors are not specific to ToF. BusI2C applies a 2 ms Wire timeout
or 2000 us soft-bus transaction budget for address0x29. This is not a guarantee
of total scheduling latency or proof of a particular electrical failure.

SensorManager attempts ToF only after accel, mag and baro work yields a slot.
There is at most one ToF bus operation per visit. Serial work can delay later
sensor visits on the sensor/serial task; controller/mixer/Blackbox work is on
the other core in the multicore path. Load can delay polls or the three-phase
completion, but there is no recorded evidence yet that motor load caused this.
Existing fields do not expose update-call gaps or which I2C phase failed.

`selectHoverHeight`: AUTO chooses enabled usable ToF, else the baro/fused
sample. Required TOF never falls back and returns invalid source0 when ToF
fails. BARO_IMU bypasses ToF. OVERRIDE returns empty here; MotionEstimator
applies the explicit positive override. AUTO also gives a positive override
priority in MotionEstimator. Source IDs: 0 none, 1 override, 2 fused baro/IMU,
3 filtered baro fallback, 4 ToF. A source0 during flight is therefore possible
by design. No fallback policy is changed by this diagnostic task.

The velocity estimator independently requires finite selected height within
flow_min_height..flow_max_height (defaults0.1..3 m), valid sample and age
strictly <120000 us. **120..150 ms-old ToF can pass source selection yet fail
the estimator.** It forces estimator source0 on failure, collapsing the above
causes into height_invalid on a FLOW frame. tick can invalidate between frames
with height_or_imu_invalid and source0. Source changes reprime velocity filters.
Source validity and estimator validity are distinct observations.

Implementation will add diagnostics only, including raw rejection detail,
update gaps and bus-phase evidence, and preserve both live selection and the
last FLOW-frame height rejection. No gains, scales, matrix, bias, yaw trim,
DIRECT behavior, sensor acceptance rules or timeouts will be changed.

## Implementation and observation semantics

`TofFilter` now retains the precise reject stage, the sample's IMU/tilt/range
flags and the bounds used for that sample. Existing `TofError` values, checks,
filtering and acceptance decisions are unchanged. A RANGE error is split
diagnostically into raw-below/raw-above and compensated-below/compensated-above.
The diagnostic does not reinterpret a previous vertical height as the current
rejected sample: `last_computed_vertical_m` and tilt factor may predate an early
status/range/IMU rejection. Filtered height is the last accepted filter output.

`TofDevice` counts update attempts, last/max update gap, ready-not-set polls,
ready/read/clear observations, maximum result interval and runtime bus failures
with failed phase. It still performs at most one bus transaction per call.
`imuAgeUs` is the IMU age at the latest update attempt; sample IMU validity is
stored separately. It is not the attitude's physical measurement age.

SerialManager captures live selection immediately after the existing estimator
tick and records a separate reason after each FLOW-frame evaluation. The same
actual selection configuration is used even if the latest ToF publication still
contains a previous configuration. These read-only fields travel in the existing
FLOW input/telemetry mailboxes to the controller/Blackbox and back to the CLI
cache. There is no separate diagnostic history or serial output in either loop.

Live selected validity, live bounds/freshness and estimator heightValid are
different: a newly recovered ToF can be selected before another FLOW frame has
updated estimator heightValid. Conversely tick may invalidate the cached
estimator between FLOW frames. The stored frame reason preserves the latest
FLOW-frame height gate and is not overwritten by a subsequent live recovery.
This is a height-gate reason, not the overall velocity rejection priority: bias
or timing could also reject that frame. Frame reason starts as FRAME_UNAVAILABLE.

No runtime settings, EEPROM schema, scheduling priority, sensor status policy,
fallback, timeout, gains, scales, rotation matrix, bias or yaw trim were changed.
Pre-existing VELOCITY_PI changes were preserved. Diagnostic copies and counters
add bounded CPU/RAM work; compilation does not measure its hardware latency.

## Append-only Blackbox mode: TOF_HEIGHT_DIAG

Appended after FLOW_VELOCITY_PI in both enum definitions and CLI names; no
existing mode or index is replaced. Fields describe the serial observation
snapshot carried to the controller, not independent fresh reads at Blackbox time.

| Field | Meaning |
| --- | --- |
| debug[0] | Raw ToF distance mm, int16 saturated; consult sample-present bit |
| debug[1] | Actual selected height mm, int16 saturated; invalid may be zero |
| debug[2] | ToF acquisition age at snapshot in ms, capped32767; -1 before first sample |
| debug[3] | Raw 4-bit device range status; -1 before first sample; accepted code11 |
| debug[4] | max(abs(sample roll),abs(sample pitch)), degrees*100; -1 if no sample/nonfinite attitude |
| debug[5] | Selected source: 0 NONE, 1 override, 2 fused baro/IMU, 3 filtered baro fallback, 4 ToF |
| debug[6] | Three 5-bit detailed reasons, decoded below |
| debug[7] | Unsigned validity flags, decoded below |

Interpret signed log words as unsigned for bit operations (`word & 65535`).
For word debug[6], live selection reason = word &31, raw ToF usability reason =
(word>>5)&31, latest FLOW-frame height reason = (word>>10)&31. Bit15 is unused.
This preserves all three stages in one log; AUTO fallback can show a ToF error
alongside selection reason0. Raw range and tilt refer to the live snapshot's
last ToF sample; a frame reason can refer to an older sample. Use ordinary log
time plus the three reasons to follow recovery rather than merging their times.

| Reason code | Meaning |
| --- | --- |
| 0 | No height rejection at this stage |
| 1 | No completed ToF sample yet |
| 2 | ToF age >=150 ms |
| 3 | Sensor raw status !=11 |
| 4 / 5 | Raw distance below min / above max |
| 6 | Either sample roll or pitch exceeds maxTilt |
| 7 | Sample IMU unavailable/stale/invalid or nonfinite attitude |
| 8 | Required selected source unavailable (e.g. no override or baro sample) |
| 9 | Source/policy mismatch, invalid policy, or required ToF reported usable but selection missing |
| 10 | Observable I2C/update failure, latched until reboot |
| 11 | No completed result within driver's150 ms deadline |
| 12 | ToF disabled |
| 13 | ToF not initialized |
| 14 | Invalid ToF configuration |
| 15 / 16 | Tilt-compensated height below min / above max |
| 17 / 18 | Selected height below / above estimator bounds |
| 19 | Selected height age >=120 ms |
| 20 | Selected height nonfinite |
| 21 | No FLOW-frame height observation yet |

Code16 retains the second production bound check, but cannot normally occur
after raw upper-range acceptance with finite permitted tilt (cos product<=1).
No test invents a physical case for that mathematically unreachable branch.
Before any sample, code1 takes priority over not-initialized; initialized and
sensor-present status are independently visible. I2C and update timeout remain
explicit even before the first completed sample. Source failure code9 is an
invariant diagnostic; it does not add a new control gate.

| Flag bit | Set means |
| --- | --- |
| 0 | At least one completed raw ToF sample (sequence nonzero) |
| 1 | Raw sample timestamp age <150 ms, independently of acceptance |
| 2 | Last raw status accepted (11) |
| 3 | Last raw distance within that sample's valid ToF configuration bounds |
| 4 | Last sample IMU-valid/fresh and finite attitude |
| 5 | Last sample tilt within configured per-axis limit, IMU valid |
| 6 | Selected HeightSample.valid, before estimator bounds/timeout |
| 7 | Actual estimator controlVelocity.heightValid after its latest tick/frame |
| 8 | ToF initialized |
| 9 | Live selected source/bounds/freshness diagnostic passes |
| 10 | ToF filter state.valid (age must be checked separately) |
| 11 | ToF enabled in current selection configuration |
| 12 | Raw ToF usability has a nonzero reason, even if fallback succeeds |
| 13 | Observed last update gap or current update age >=50 ms |
| 14 | ToF BUS fault currently latched |
| 15 | Diagnostic snapshot age at log/query >=50 ms |

Bits2..5 are sample facts, not claims that an old sample is still usable. Bit13
is a diagnostic threshold only, not a new timeout. A short missed poll may not
set it. Historical max gaps are available in CLI. Bit15 separates delayed
diagnostic transport from a normally updated snapshot with a stale ToF sample.
If CPU starvation also prevents logging, only a later gap/max-counter can reveal
it; no software-only trace can reconstruct missing hardware timestamps.

## Read-only CLI

New command `tof_height_diag_status` requires disarmed and ARM switch off.
It uses the existing cached controller telemetry and CLI scratch buffer, prints
all eight-field meanings in readable form, numeric/human-readable reasons,
selected and estimator source IDs, source policy, individual validity flags,
sample bounds/angles, filtered and last-computed vertical height, estimator
bounds, both timeouts, snapshot/frame/selected ages, IMU age, update and sample
gaps, not-ready count, transaction duration/max/count, timeouts and bus failures.
The three I2C phases are 0 ready poll, 1 result read, 2 interrupt clear;
3 is re-enable discard/clear; last_failure_phase255 means none recorded.
Boot init failures need not have a runtime phase/count.

`tof_status` and `hover_timing_status` remain available for configured I2C pins,
speed, global I2C errors, gyro/controller cadence and existing detailed ToF data.
Global I2C errors include other devices; `bus_failures` is specific to this
runtime ToF state machine. Low-level NACK versus clock stretching versus noise
is not exposed by BusDevice's bool/length result and is explicitly UNKNOWN.
Ready-to-clear time measures host state-machine latency, not sensor exposure.
Sample age is capped in the compact Blackbox/CLI summary; update/selected ages
and counters retain uint32 microseconds. Unknown IMU age is UINT32_MAX.

## How to distinguish the flight causes

| Evidence | Interpretation supported |
| --- | --- |
| status !=11, young age, reason3 | Sensor returned an unacceptable result; not a freshness timeout |
| reasons4/5 or15/16 | Raw or compensated range violated ToF bounds |
| reason6 or7 | Tilt or IMU dependency rejected the raw sample |
| source4, bits1/6 set, bit7 clear, reason19 | Candidate ToF is young enough for selection but too old for estimator (120..150 ms gap) |
| reason17/18 | Estimator range limits differ from ToF acceptance |
| source0 with required TOF | Expected loss of selection after unusable ToF; no fallback |
| AUTO source4 ->2/3 | Explicit fallback; not an unexplained sensor-axis change |
| reason10 and bit14, bus_failures grows | Read/write failure latched sensor off; inspect last failure phase |
| reason11, growing not_ready_count with short update gaps | Polling continues but no completed result; does not prove electrical cause |
| large update gaps/age, bit13, larger ready_to_clear_us | Host service delays are observed; CPU/motor load causation still requires correlation |
| bit15 | Snapshot transport or task progress is stale; do not read its flags as current measurements |

## Regression coverage

Existing ToF bounds/status/tilt/IMU, wrap/freshness/filter, source policies,
controller combinations, driver transaction bound and failure-latch tests remain.
Five new tests in `test/test_flow_hold/tof_height_diag_tests.h` cover:

| Test | Coverage |
| --- | --- |
| tof_diag_filter_reasons | Status, raw low/high, roll/pitch tilt, invalid/nonfinite IMU, compensated below-min, config/disable/init reasons and recovery |
| tof_diag_no_sample_stale_and_two_timeouts | No sample, 119999/120000/149999/150000 us boundaries, selected source0 and wrap/recovery |
| tof_diag_source_transitions_and_estimator_bounds | Required ToF, AUTO fallback/recovery, baro2/3, explicit/legacy override, missing source, range limits, nonfinite and invariant failure |
| tof_diag_bus_phases_and_scheduler_observations | Mocked I2C failure in all four phases, no retry after latch, observed update gaps, ready-to-clear latency and not-ready timeout |
| tof_diag_encode_cli_and_controller_copy | Field units/packed reasons, absent/stale flags, status formatting, no snapshot mutation, actual FlowHold telemetry copy and changed policy context |

The initial below-min test incorrectly expected a newly low raw measurement to
immediately replace a previously higher filtered height. Its setup now resets
filter priming before testing the estimator bound; production filtering was not
changed. An ESP32 Arduino DISABLED macro collision was fixed by renaming only
the diagnostic enum symbol to SENSOR_DISABLED.

## One short flight test (operator action only)

After this firmware is installed separately, keep ARM off. Record the existing
configuration and both status outputs. Change only the debug mode:

```text
build_info
dump
tof_status
tof_height_diag_status
set debug_mode TOF_HEIGHT_DIAG
save
reboot
get debug_mode
tof_status
tof_height_diag_status
```

`save` commits the entire current configuration. Confirm existing Blackbox
storage/logging works and keep the same height policy, ToF limits, gains,
DIRECT/PI configuration, scales/K/bias/yaw trim used for the comparison. The
command sequence deliberately does not enable a controller or modify these.
Perform one short manually controlled flight using the already established
procedure, at the height where the fault was observed. Do not rely on FLOW hold
while its height input is invalid. End the test if ordinary manual control is
not maintained; no repeated calibration or timing campaign is requested.

After landing/disarming, before rebooting, save the complete Blackbox file and:

```text
tof_height_diag_status
tof_status
hover_timing_status
```

Post-flight status cannot recover a cleared transient sample reason; use the
flight log for transient reasons, and CLI counters/maxima for persistent timing
or bus evidence. Return to the previously recorded debug mode afterward if
desired. No upload, hardware setting command or motor operation was executed
as part of this implementation.

## Verification results

| Check | Final result |
| --- | --- |
| Full native suite, 15 groups | 420/420 PASS (415 existing + 5 new) |
| FLOW hold group | 116/116 PASS, including ToF, DIRECT, persistent bias and yaw trim |
| FLOW velocity group | 61/61 PASS |
| Remaining 13 groups | 243/243 PASS |
| ESP32-S3 release build | SUCCESS |
| Static RAM | 246376 / 327680 bytes (+1328 vs preceding PI diagnostic build) |
| Flash | 1110825 / 6553600 bytes (+4332) |
| Actual Xtensa Cli::execute frame | 912 / 1536 bytes, unchanged |
| SerialManager::update / FlowHold::update / Controller::outerLoop frames | 1104 / 1136 / 96 bytes |
| git diff --check | PASS |
| Upload / settings save / motor operation | None |

Stack frames are compiler observations, not a total nested task-stack bound or
hardware high-water measurement. Native I2C tests use a deterministic bus mock;
they validate observed failure classification, not electrical behavior. Flight
diagnosis remains pending the requested log. All final native groups and the
target build completed successfully; no failing test remains.

Commands: `pio test -c test/all_native.ini -e native`, `pio run -e esp32s3`,
`python tools/check_cli_stack.py --objdump <Xtensa objdump> --elf .pio/build/esp32s3/firmware.elf`,
and `git diff --check`. Logs: `.pio/tof-height-diag-tests.log`,
`.pio/tof-height-diag-build.log`; initial targeted findings are in
`.pio/tof-height-diag-targeted.log`. PlatformIO used its existing external cache.

Files for this task: `Control/Hover.h`, new `Control/TofHeightDiagnostics.h`,
`Device/TofDevice.h`, `SensorManager.cpp`, `SerialManager.h/.cpp`,
`Control/FlowHold.h`, `Blackbox/Blackbox.cpp`, `Cli.h`, debug enums in
`ModelConfig.h` and `lib/betaflight/src/platform.h`, new
`test/test_flow_hold/tof_height_diag_tests.h`, its runner, and this report.
The preceding PI task's working-tree changes remain intact.
