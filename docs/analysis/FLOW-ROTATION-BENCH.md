# Fixed-candidate rotation bench validation — 2026-10-14

This is a props-off subtraction test, not a new calibration campaign. No
coefficients were applied, saved or flashed by this task. No timing shift,
controller, PID, mixer, motor, filtering, gains or acceptance gates were changed.
The historical matrix is a candidate, not an established physical calibration.

## Settings and exact runtime math

`flow_rot_x_roll`, `flow_rot_x_pitch`, `flow_rot_y_roll`, `flow_rot_y_pitch`
are signed counts/radian. Source defaults are all zero; `flow_rot_comp_enable`
defaults to zero. Actual device RAM and saved EEPROM values are UNKNOWN here.
Record them before testing with `get flow_rot_` and record `get flow_hold_enable`.
`Cli.h` binds these names to `flowHoldConfig.velocity`; runtime `set` updates
that configuration and revision. `Model::save` copies it to `config.flowVelocity`,
and the appended velocity EEPROM block persists it. Thus unsaved changes are
RAM-only and reboot reloads the previously saved values, which need not be zero.
Do not issue `save` during this test or save other settings incidentally.

`MotionEstimator::updateControlVelocity` computes:

```
correctedX = rawX - biasX
correctedY = rawY - biasY
rX = kXR * dRoll + kXP * dPitch
rY = kYR * dRoll + kYP * dPitch
tX = correctedX - rX
tY = correctedY - rY
```

The rX/rY equations execute only when compensation is enabled, both matrix rows
are nonzero, and gyro timing is valid. Otherwise rX/rY remain zero and tX/tY
remain corrected counts. The subtraction precedes axis inversion, swapping,
positive translation scales, height conversion and velocity filtering. Do not
negate these coefficients to account for later axis mapping. Valid height and
translation scale are unnecessary for count-domain subtraction, but are required
for the subsequent usable metric velocity estimate.

## Temporary commands (print only; not executed)

Keep props removed, disarmed and ARM request off. Record existing settings first.
For full candidate A:

```
set flow_hold_enable 0
set flow_rot_comp_enable 0
set flow_rot_x_roll -9192.99
set flow_rot_x_pitch 189.87
set flow_rot_y_roll -233.58
set flow_rot_y_pitch 9369.13
set flow_rot_comp_enable 1
```

For diagonal candidate B:

```
set flow_rot_comp_enable 0
set flow_rot_x_roll -9192.99
set flow_rot_x_pitch 0
set flow_rot_y_roll 0
set flow_rot_y_pitch 9369.13
set flow_rot_comp_enable 1
```

FLOW hold stays disabled for both. Compensation enable permits estimator
subtraction; it does not enable the FLOW controller. Restore recorded RAM settings
when finished or reboot to saved settings. No automatic save or restore is executed.

## Existing diagnostic, extended rather than duplicated

Use `flow_time_trace` immediately after motion. Its 32-row ring now additionally
stores `bias_valid`, `height_valid`, `gyro_coverage_valid`, `rotation_valid`,
`rX`, `rY`, `tX`, `tY` from the same `controlVelocity` snapshot. All optical,
sequence, timestamp and timing fields remain. `gyro_coverage_valid` is the
runtime combined gyro/IMU/FLOW timing validity; existing `coverage_valid` is
history integration coverage alone. No invalid row is made valid by this trace.
`sequence` remains the host parser publication counter, not a hardware counter.
Physical UART arrival/exposure remain unknown. Querying prints only and can affect
later scheduling; no printing happens during motion recording.

`flow_velocity_debug` gives one current estimator snapshot, including rotational
and translational counts. `flow_velocity_preview` is an isolated PI preview;
it is not a complete frame-history recorder. Neither replaces the ring dump.
Older trace files without `bias_valid` and `gyro_coverage_valid` are rejected by
the new analyzer: validity must not be inferred from a nonzero bias value.

## Short hardware procedure

Use a fixed textured surface, working height and already validated bias. Keep
FLOW hold disabled throughout. Do not fly or arm. Apply candidate A temporarily
only if testing the firmware's live subtraction; offline A/B comparison itself
needs no installed candidate. Wait for setting transitions to clear while still.

For Roll: hold still about 0.5 seconds, rotate briefly around the sensor with
minimal translation and little Pitch/Yaw, stop, and immediately issue
`flow_time_trace`. Keep tilt modest (within 20 degrees); avoid a violent jerk.
Save the entire dump as `roll1.txt`. At 25 Hz the ring spans only 1.28 seconds:
do not insert other commands or a long stationary pause before querying.
Repeat once as `roll2.txt`, ideally opposite direction.

For Pitch: repeat independently with little Roll/Yaw as `pitch1.txt` and
`pitch2.txt`, again opposite directions where practical. These are four short
validation events, not fitting captures. A truncated onset/stop, too few excited
rows, mixed-axis motion or sensor translation requires an inconclusive assessment,
not threshold relaxation. Validity gates cannot detect all physical translation.

Compare BOTH fixed matrices on exactly these same saved rows:

```
python tools/analyze_flow_rotation_bench.py --roll docs/measurements/roll1.txt docs/measurements/roll2.txt --pitch docs/measurements/pitch1.txt docs/measurements/pitch2.txt --output bench-results.json
```

No fitting, lag search, scale estimation or hardware access occurs. Live rX/rY/tX/tY
show the currently installed candidate; offline residuals are recomputed separately
for each fixed candidate. Do not confuse these two sources. For an additional live
B check, enter B and repeat a short event; do not compare unrelated motions by eye.

## Objective criteria fixed before new data

Each labelled trial uses finite rows with timing_valid, coverage_valid,
gyro_coverage_valid and bias_valid all one. It requires raw-bias consistency,
absolute dominant-axis increment >=0.002 rad/frame (existing excitation floor),
and dominant increment >=3 times the other increment. No optical-output selection
is used. Duplicate sequence/timestamp rows are removed; overlapping files do not
count as independent trials. Use separate files for separate trials; do not merge
boots into one file. Timestamp collisions across boots conservatively prevent PASS.

Report X/Y RMS before and after, residual mean, Pearson correlation of predicted
rotation versus corrected counts, fixed-prediction centered R2, main residual/before
RMS ratio and percentage reduction, and cross-channel RMS. Undefined correlation
or R2 is null. These are counts-domain statistics, not velocity or physical accuracy.

Per-trial FAIL: main RMS grows, main correlation is nonpositive when defined, or
residual projection onto corrected main signal is below -0.10. The projection
is sum(t*c)/sum(c*c): a large negative value exposes over-subtraction/reversal.
Small pointwise sign crossings near zero are not themselves proof of bad signs.

Per-trial PASS requires >=10 selected rows, main RMS ratio <=0.50 (>=50% reduction),
main correlation >=0.80, residual projection >=-0.10, and cross RMS no greater than
max(5 counts, 1.10 times pre-compensation cross RMS). Otherwise MARGINAL. These are
provisional engineering screening margins, not manufacturer specifications or
thresholds selected to pass these candidates. Five counts is an explicit practical
cross-channel allowance, not a measured sensor noise floor.

Overall PASS requires at least two nonoverlapping trials on EACH axis and every
included independent trial passing. Any failed independent trial makes overall
FAIL; missing/insufficient evidence is MARGINAL. Inspect rejected rows and complete
motion coverage even when the numerical screen passes.

If both candidates pass and every paired trial differs by <=5 percentage points
of main reduction and <=5 counts cross RMS, prefer DIAGONAL for further testing
as practically equivalent. This does NOT establish statistical equivalence within
measured noise. Full is selected only if it passes and diagonal does not, or both
pass with no paired degradation and improvement beyond those margins on both axes.
Otherwise selection stays undecided. Repeated held traces, not fitted coefficients,
provide evidence. No selection here authorizes flight.

## Next stage only: translation scale

After rotation bench proof, current exact syntax is:

```
flow_translation_capture 5
flow_translation_analyze X 0.5
```

Capture a separate measured Y displacement, then:

```
flow_translation_capture 5
flow_translation_analyze Y 0.5
```

Uppercase X/Y and signed actual distance in meters are required; use -0.5 for
opposite direction. Duration accepts integer 1..10 seconds. Wait for completion
and the entire dump before analyzing. `flow_translation_capture_status` and
`flow_translation_capture_cancel` also exist. CLI uses `FlowRotationCapture` in
translation mode; `translationFit()` accumulates valid height-weighted residual
counts and `analyze()` checks axis/sign, cross motion and capture quality before
printing a scale proposal. It neither applies nor saves that proposal. Respect
current axis mapping when labelling actual motion. No translation scale was
estimated or modified in this task.

## Readiness

| Item | State | Evidence |
|---|---|---|
| Bias calibration | DONE | User-reported independent validation; retain valid state per frame |
| ToF | DONE | User-reported working hardware |
| Rotation matrix candidate | AVAILABLE | Fixed full and diagonal candidates |
| Rotation compensation bench proof | NOT DONE | No new extended bench traces supplied |
| Translation scale X | NOT DONE | No validated result supplied |
| Translation scale Y | NOT DONE | No validated result supplied |
| Velocity estimate m/s | NOT READY | Rotation/translation validation pending |
| VELOCITY_PI | NOT READY | Bench and metric-scale prerequisites pending |
| FLOW-assisted flight | NOT READY | No flight authorization or validation |

## Verification

| Check | Result |
|---|---|
| Full native suite | 393/393 PASS |
| Fixed-matrix Python analyzer | 5/5 PASS |
| ESP32-S3 build | SUCCESS |
| Static RAM | 244744/327680 bytes; +640 versus optical trace build |
| Flash | 1095193/6553600 bytes; +52 |
| Xtensa Cli::execute frame | 912/1536 bytes |
| git diff --check | PASS; existing line-ending warnings |

Ring remains 32 rows: 100 bytes/row, complete trace 3212 bytes. The dispatcher
frame measurement is not total task stack usage. Firmware diagnostic edits only
copy snapshot fields and format them; control equations are unchanged. Native
fixtures verify enabled subtraction snapshots with FLOW hold disabled, validity,
frame identity, bias changes, overwrite order and existing controller regressions.
Python tests cover fixed ideal signals on both axes, wrong signs, overcompensation,
insufficient excitation, invalid/missing fields, duplicate/overlapping trials and
independent-trial selection. Synthetic tests are not hardware bench proof.

Changed files: `lib/Espfc/src/FlowTimeTrace.h`, `lib/Espfc/src/MotionEstimator.h`,
`test/test_flow_velocity/time_association_tests.h`, new
`tools/analyze_flow_rotation_bench.py`, `tools/test_analyze_flow_rotation_bench.py`,
this report and `FLOW-TIMING-AUDIT.md`. Earlier dirty work was preserved.
Logs: `.pio/rotation-bench-tests.log`, `.pio/rotation-bench-build.log`.
No firmware upload, settings execution, EEPROM save, arming or motor operation
was performed.
