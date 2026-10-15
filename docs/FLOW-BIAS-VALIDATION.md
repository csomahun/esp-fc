# Stationary FLOW bias acceptance fix ? 2026-10-14

## Confirmed defect and evidence

The pre-fix `MotionEstimator::calibrationSample` accepted a population standard
deviation up to **100 counts/frame on either axis**. Thus the reported
58.23/62.54 passed by design. It immediately installed the 100-sample mean; no
independent validation followed. The rejected raw samples did not enter Welford's
sum, but rejecting a frame did not discard the already accumulated samples.
The accepted dataset could consequently span unreliable intervals.

The reported independent stationary measurements (X mean 0.892..1.112, Y mean
-0.256..0.688; sigma X 3.02..4.31, Y 5.70..7.06) contradict the installed
-20.16/+12.84 bias. Subtracting that bias produces approximately +21/-13 counts
per frame without corresponding physical motion. That can drive DIRECT's offsets;
it establishes a calibration defect, not that every flight departure has this cause.
No manufacturer specification or startup frame recording establishes exactly which
physical startup motion or sensor transient contaminated the original window.

### Existing startup path audited

- `SerialManager::begin` calls `beginStartupCalibration` once per boot. Bias is
  runtime RAM, not saved in EEPROM. The persisted switch enables/disables auto-zero.
- Auto collection starts after the existing **1.5 s** delay, not immediately at boot.
  Before this follow-up an attempt had an **8 s** timeout (separate from settling); the current timeout is **12 s**; automatic failures retry after **1 s** until
  success or the existing ARM/ARM-request/manual-ownership stop condition.
- `SerialManager::update` supplies the latest IMU snapshot, services calibration,
  then passes complete UART frames to `MotionEstimator::onFlow`.
- `FlowUart::update` marks backlog (>14 available bytes until drained), parser
  error recovery and >5 ms packet assembly unreliable. Both coordinates come from
  one complete packet. Duplicate consumed sequence numbers are ignored.
- Previously a valid frame younger than 250 ms and `timingReliable` could count,
  without a separate contiguous calibration-interval check.
- Gyro stationarity **was already enforced** in the runtime path: fresh finite IMU,
  angular-rate vector magnitude <=0.05 rad/s and acceleration magnitude within
  9.80665 +/-0.5 m/s?. The missing protection was not simply an absent gyro check.
- No cumulative attitude excursion or half-window mean stability check existed.
  Constant-speed translation is unobservable from these IMU tests alone.

## New acceptance and state transitions

The production entry point remains `onFlow`; `calibrationSample` is its statistical
accumulator, also exercised directly by unit tests. It does not replace the runtime
frame/IMU checks.

1. Keep the 1.5 s settling period. Ignore timestamps at/before the attempt start,
   unreliable/batched/slow-assembly frames, invalid/stale packets and nonfinite data.
2. After each reset, consume one reliable frame only to establish the time boundary.
   Subsequent calibration intervals must be **5 ms <= dt <120 ms**. No samples
   from before a broken interval are carried into the next candidate.
3. Require the existing fresh IMU (<50 ms), gyro norm <=0.05 rad/s and acceleration
   norm limit. Additionally, each attitude axis must remain within **0.035 rad
   (about 2 degrees)** of the candidate's initial attitude, including validation.
   Angular differences wrap at +/-pi. Serial service also checks motion/freshness
   between FLOW frames and resets on a >=120 ms FLOW gap.
4. Collect **100 consecutive usable samples**, using Welford mean/population variance.
   Both axes must have **sigma <=10 counts/frame**. This is an empirical screen:
   above the supplied worst stationary sigma 7.06 with margin, far below 60.
   It is not an optical quality specification and must be rechecked on hardware.
5. Compare the first 50 and last 50 sample means independently on each axis:

   `abs(meanA-meanB) <= max(3 counts, 3*sqrt(sigmaA?/nA + sigmaB?/nB))`.

   The 3-count floor accommodates frame quantization and small mean fluctuations;
   the variance term scales with measured scatter. Correlated optical noise means
   this is an engineering consistency screen, not a statistical confidence guarantee.
6. Keep calibration invalid and the proposed mean unapplied. Collect **50 new,
   independent validation samples**, subject to the same timing/IMU/attitude gates.
   Require sigma <=10 and compare their means with the 100-sample candidate using
   the same tolerance. Only then install the candidate mean and mark it valid.
   Validation does not pull a bad candidate toward its own average to hide a mismatch.

At about 25 Hz this requires 151 received frames including timing priming: roughly
6 seconds of clean collection, or roughly 7.5 seconds including startup settling.
The 12-second attempt deadline bounds retries; movement resets the candidate
within that deadline rather than extending it indefinitely. On timeout the automatic
policy may start a fresh attempt after its normal retry delay. Manual failed attempts
still require an explicit retry. ARM/ARM-request interruption remains unchanged.

Timing/motion interruption discards candidate, half-window and validation statistics.
It does not reinstate the previous bias. Numerical old bias values may remain for
inspection, but `biasCalibrated` stays false. Both DIRECT and VELOCITY_PI retain
their existing `bias_uncalibrated` gate. No gain, sign, mapping, PID, motor or mixer
change is included. No EEPROM fields/version or Blackbox layouts are changed.

Reasons exposed: `uart_startup_settling`, `insufficient_contiguous_samples`,
`imu_invalid_or_stale`, `gyro_not_stationary`, `motion_detected`,
`flow_variance_too_high`, `flow_mean_unstable`, `validation_failed`, plus existing
arming/timeout reasons. `last_window_failure` and `candidate_window_resets` expose
transient restarts even when the attempt later succeeds. `validation_samples` must
be consulted with the reported validation means; zero samples do not prove zero error.

No median/MAD-based sample trimming is used: removing contaminated rows could mask
movement and assemble a false stationary dataset. The entire candidate is rejected
or reset. Existing quality diagnostics still provide median/MAD for inspection.

## Buffered frames and protocol limits

A backlog cannot enter a candidate as accepted rows, and the first post-backlog frame
only primes timing. No UART buffer flush or new sensor delay was introduced. Host
decode timestamps cannot identify the exposure time of a lone delayed frame that has
no sensor timestamp/sequence ID. An entirely constant translation can also resemble
a constant bias. Thus the aircraft and viewed surface **must actually remain still**.
The new checks substantially reject the reported failure but do not prove physical
stationarity from firmware alone.

The parser decodes signed X/Y per-frame motion-like values, not absolute coordinates.
Your stationary data support a naturally near-zero output with a possible small
X offset around +1. Neither the parser nor the supplied data prove factory bias
removal or a universal zero across lighting, temperature and surfaces. Bias correction
is therefore retained, measured per boot and validated; no zero or +1 is hard-coded.
The Y translation values up to -272 counts/frame establish responsiveness in that
test, so a dead Y channel is not the working diagnosis.

## Read-only independent diagnostic

With propellers removed and disarmed, after calibration has completed:

```text
flow_bias_validate 5
```

Remain stationary for more than 5 seconds, then request the frozen report:

```text
flow_bias_validate
```

The command reports stored bias, raw mean/sigma, corrected mean/sigma, recommended
bias (= observed raw mean), stored-minus-observed difference, samples/rejections,
PASS/FAIL and `NOT_APPLIED`. Corrected sigma equals raw sigma for a fixed bias.
It never applies or saves a recommendation. Isolated timing or missing/stale IMU
rows are skipped, not automatically fatal. PASS requires at least 50 accepted rows,
at most 20% rejected rows, no accepted-data gap >=120 ms, sigma <=10 on both axes,
and mean difference <=`max(3,3*sigma/sqrt(n))` per axis. Known motion, arming or
an ongoing calibration/bias change are fatal. See the follow-up audit below.
The independent check treats stored bias as fixed, so its tolerance is intentionally
stricter than the candidate-versus-validation test. Short 1-second runs at 25 Hz
cannot meet 50 samples; use 5 seconds. `recommendations_valid=0` means a rejected
window's displayed averages must not be used as calibration values.

`flow_calibration_status` also reports `validation_raw_mean_x/y`,
`validation_corrected_mean_x/y` (relative to the proposed candidate),
`validation_stddev_x/y`, `validation_samples`, and window resets/failure.

## Rotation workflow clarification

Use option B: a **single capture containing two independent motion segments**.
For example, `flow_rot_capture 10`: first gently rotate back/forth around Roll,
return near level, then gently rotate back/forth around Pitch before capture ends.
Keep within the existing tilt limits and minimize sensor translation. Do not perform
one diagonal oscillation, and do not make separate captures expecting them to combine.
The CLI announces this requirement and quality messages explicitly refer to one
capture. The existing full two-input/two-output least-squares fit remains unchanged.

245/251 accepted pitch-only rows do not supply missing Roll excitation. A condition
number around 429 still exceeds the unchanged limit 100. Neither case warrants
coefficients or weaker rejection. Both axes must have RMS excitation >=0.002 rad/frame,
acceptable fit quality and timing. A good zero calibration must precede this fit.

## Propeller-off validation after user-installed firmware

1. Remove all propellers. Keep ARM off. Secure the aircraft about 0.6 m above the
   same stationary textured surface before powering it. Do not reposition it during
   boot. Keep gains/mapping/motor settings unchanged; disable FLOW correction for
   this bench check (`set flow_hold_enable 0`, no save required for the current boot).
2. Let it remain still for at least 10 seconds, then record:

   ```text
   build_info
   flow_calibration_status
   flow_axis_trace
   ```

   Require `calibration_valid=1`, 100 candidate samples and 50 validation samples,
   sigma <=10 on both windows, and small validation corrected means. A reason or
   retry state is an instruction to investigate, not to force validity.
3. Run `flow_bias_validate 5`, wait, then `flow_bias_validate`. Repeat three times.
   Send all reports, including FAIL reports. The stored bias should agree with
   the observed means within the reported algorithm, not necessarily equal zero.
4. With props still removed, run `flow_calibrate_zero` and deliberately move/rotate
   during collection. `flow_calibration_status` must show an invalid calibration
   until a full new quiet candidate and validation pass; check resets/reasons.
   Return stationary and repeat manually if the 12-second attempt times out.
5. Reboot in the fixed stationary position twice and repeat steps 2?3. Send those
   outputs plus `hover_timing_status` snapshots 30 seconds apart to compare runtime.
6. Only after bias validation passes, perform the single-capture Roll-then-Pitch
   rotation calibration and repeat the labelled translation tests in
   [FLOW-AXIS-CALIBRATION.md](FLOW-AXIS-CALIBRATION.md). This is not permission to
   assume the aircraft's attitude/thrust problems have been resolved.

## Follow-up: skipped diagnostic rows, timeout and observability

### False FAIL root cause

The previous diagnostic executed `failed=true` for **every** rejected row.
`complete && !failed` therefore vetoed good numerical statistics. This explains
why 117/8, 114/11 and 240/10 accepted/rejected datasets could fail with sub-3-count
mean differences. The historical output did not identify which gate rejected the
rows, so their exact hardware rejection cause cannot be reconstructed.

The read-only diagnostic now separates accepted statistical rows, skipped rows
and a latched fatal reason. It does **not** relax the startup/manual bias setter:
that still requires a fully contiguous 100+50 sample sequence and resets on every
bad interval/movement as before. Diagnostic skips never enter mean or variance.

- `samples`: accepted statistical rows; `rejected`: skipped rows.
- `timing_rejected` and `imu_rejected`: overlapping diagnostic rejection counters.
- Isolated timing/missing-IMU rows may be skipped. To avoid presenting a sparse,
  unobservable recording as stationary, at least 80% of received rows must be
  accepted and no gap between accepted rows may reach 120 ms. The same gap limit
  covers the beginning/end of the requested interval. This diagnostic coverage
  screen tolerates the supplied 4?8.8% isolated skips; it is not a sensor spec.
- A fresh IMU that actually exceeds the unchanged motion thresholds is fatal,
  even for one row. Missing/stale IMU is skipped subject to coverage limits.
- `failure_reason`: `capture_incomplete`, the first latched fatal reason,
  `insufficient_samples`, `timing_invalid` (excess skips), `variance_too_high`,
  `mean_mismatch`, or `none`, in that priority order.
- Fatal reasons: `motion_detected`, `timing_invalid`, `bias_changed`, `armed`.
  `fatal_invalidation_reason` exposes the latch even while a run is PENDING.
- `recommendations_valid=1` means the observed mean came from a usable quiet
  dataset. It can coexist with `mean_mismatch`: the proposed bias differs from
  the stored bias. It is still never applied automatically.
- `elapsed_ms` and `remaining_ms` show capture progress. Completion is checked
  against the requested deadline; a late CLI query cannot create an artificial
  missing-data tail. Completed results remain frozen.

### Timeout audit and derivation

The old 8 seconds started **after** the 1.5-second settling delay, so the previous
first-attempt boot budget was 9.5 seconds, not 8. A 25 Hz clean sequence took about
6.04 seconds including priming and did fit. The supplied 5529 ms, 100+37-sample
snapshot is not itself evidence of timeout; about 0.52 seconds of clean data
should complete it. Resets or later interruptions can nevertheless exhaust the
old deadline.

The new attempt budget is **12,000,000 us**, with settling still separate:

```text
nominal observed rate:                 approximately 25 Hz
design minimum for timeout budget:    20 Hz (20% below nominal, not a guarantee)
priming + candidate + validation:     1 + 100 + 50 = 151 frames
clean collection budget:              151 / 20 = 7.55 s
bounded partial-window/reset margin:  4.45 s
attempt deadline:                     12.00 s
initial settling + attempt:           13.50 s
```

No reset extends the current attempt deadline. Automatic retry retains its
existing 1-second delay and ARM/manual-ownership rules; persistent motion stays
invalid. Rates below the design envelope can still time out rather than reducing
required samples or weakening stationarity.

### Calibration counters and build identification

`flow_calibration_status` now adds boot-lifetime counters (survive manual retries):

| Field | Counted event |
|---|---|
| `gyro_rejection_count` | gyro-rate or invalid/stale IMU rejection/reset |
| `timing_rejection_count` | unreliable UART or insufficient contiguous timing reset |
| `attitude_rejection_count` | excessive attitude excursion or acceleration magnitude |
| `variance_reset_count` | candidate variance failure |
| `mean_stability_reset_count` | candidate half-window mean mismatch |
| `validation_reset_count` | any reset/failure while independent validation is active |

These are events, not disjoint frame counts: serial-service checks can trigger a
reset between frames and validation resets overlap other causes. Attempt-local
`candidate_window_resets` retains its previous meaning.
`calibration_attempt_timeout_ms=12000` exposes the compiled deadline. The gyro
limit remains 0.05 rad/s.

`build_info` is now a small read-only alias of the existing version output plus
`compiled=__DATE__ __TIME__` from the CLI compilation unit. It does not claim a git
revision/source hash and uses no additional large automatic buffer.

### Prop-off retest for this follow-up

Keep the aircraft fixed about 60 cm above the same textured stationary surface,
with propellers removed and ARM off. After installing the firmware yourself,
leave it undisturbed for 15 seconds. Run:

```text
build_info
flow_calibration_status
flow_bias_validate 5
```

After more than 5 seconds run `flow_bias_validate` without arguments. If PENDING,
wait for `remaining_ms` then query again. Repeat three 5-second runs and one
10-second run, saving all outputs and reasons, including failures. Check that
small isolated rejected counts no longer force FAIL when statistics/coverage pass.
Record another `flow_calibration_status` to compare lifetime rejection counters.

For the deliberate motion test, start `flow_calibrate_zero`, gently move during
collection with props removed, then return to rest. Confirm invalidity and rising
reset counters during motion. A later full clean 100+50 sequence may succeed
within the same 12-second attempt; otherwise an explicit manual retry is needed.
Do not interpret FAIL as permission to raise the gyro threshold. Send the entire
CLI transcripts; no gains, scales, rotation coefficients or signs need changing.

## Files and verification

New: `Control/FlowBias.h`, `FlowBiasValidation.h`,
`test/test_motion_estimator/bias_validation_tests.h`.
Modified for this fix: `MotionEstimator.h`, `Cli.h`, rotation quality messages in
`FlowRotationCapture.h`, the motion/hold/rotation regression expectations, and docs.
The workspace contains other earlier/unrelated changes; they are not part of this fix.

Tests reproduce contaminated mean -20/+13 with sigma60, a subsequent clean +1/0
mean with sigma4/7, independent validation mismatch, half-window mean drift,
contiguous resets on timing/gyro/attitude, diagnostic PASS/FAIL/no mutation/arming,
and revised threshold boundaries. Existing DIRECT, PI, AltHold and motor regressions
are included in the full native run. Final measured build results follow below.

| Initial bias-fix check (before follow-up) | Result |
|---|---|
| Complete native suite | **375/375 PASS** (4 additional regression groups) |
| ESP32-S3 build | **SUCCESS** |
| Static RAM | 239464 / 327680 bytes |
| Flash | 1073825 / 6553600 bytes |
| Xtensa `Cli::execute` frame | **912 bytes**, below 1536-byte budget |
| `git diff --check` | PASS; existing line-ending warnings only |
| Hardware upload / motor activation | None |

Commands: `pio test -c test/all_native.ini -e native`, `pio run -e esp32s3`,
`python tools/check_cli_stack.py --objdump <Xtensa objdump> --elf .pio/build/esp32s3/firmware.elf`,
and `git diff --check`. Logs: `.pio/flow-bias-tests.log`, `.pio/flow-bias-build.log`.
The build retains existing vendored Blackbox const-qualification and framework
return-value warnings; no new calibration warning was reported. The stack result
is the dispatcher frame, not total task stack usage. No hardware calibration or
flight success is claimed by these host/build checks.

### Follow-up verification — 2026-10-14

| Check | Result |
|---|---|
| Complete native suite | **378/378 PASS** |
| ESP32-S3 build | **SUCCESS** |
| Static RAM | 239512 / 327680 bytes |
| Flash | 1075801 / 6553600 bytes |
| Actual `Cli::execute` frame | **912 / 1536 bytes** |
| `git diff --check` | PASS; existing LF/CRLF warnings only |
| Flashing / hardware activation | None |

Three additional test groups cover all three supplied count/statistic cases,
high variance (13.4/32.5), exact rejection reasons, elapsed/remaining reporting,
late-query freezing, arming, bias change, real motion, 25 Hz startup completion,
recovery after discarded windows beyond the former 8-second deadline, sustained
motion timeout and rejection counter updates. Existing contaminated-bias, variance,
contiguous-window, DIRECT/PI, AltHold, mixer and motor regressions remain passing.

Follow-up files: `FlowBiasValidation.h`, `MotionEstimator.h`, `Cli.h`,
`test/test_motion_estimator/bias_validation_tests.h`, its runner and timeout
expectations, `test/test_flow_hold/test_flow_hold.cpp`, and these calibration docs.
Logs: `.pio/flow-bias-followup-tests.log`, `.pio/flow-bias-followup-build.log`.
The build and stack checks validate software artifacts, not physical flight behavior.

## Rotation consensus follow-up

See [FLOW-ROTATION-CONSENSUS.md](FLOW-ROTATION-CONSENSUS.md) for the current
bounded multi-capture history and independent hold-out workflow. Each capture
still requires both Roll and Pitch excitation. Single-fit automatic setting
suggestions are superseded by explicit `flow_rot_consensus recommend` after
individual quality, repeatability and new hold-out validation pass. Bias
acceptance is unchanged. No coefficients are automatically applied or saved.
