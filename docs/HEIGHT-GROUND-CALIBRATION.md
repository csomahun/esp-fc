# Ground baseline acquisition: hardware-informed revision

This revision changes only ground acquisition, its diagnostic status, and tests.
The fixed observer prediction/correction equations, stationary anchoring, pressure
filters, divergence handling, motors/mixer, receiver, PID, FLOW calibration/signs,
and IR are unchanged. No settings or EEPROM layout changed. Nothing was flashed.

## Why the stationary hardware was rejected

The previous implementation required all of these:

- Raw pressure SD <=12 Pa and naive SD/sqrt(N) <=0.75 Pa.
- Four one-second block means with estimated standard error <=0.75 Pa.
- First/second two-second means differing by <=2 Pa.
- Every consecutive pair of one-second means differing by <=3 Pa.

Your stationary characterization measured one-second jumps up to 7.4 Pa and
two-second jumps up to 3.4415 Pa, while the two five-second means differed by only
0.19595 Pa. Its one-second mean SD was 2.6041 Pa. The short-window conditions were
therefore too restrictive for this hardware's stationary correlated noise.
`last_rejection=WINDOW_MEANS_DRIFTING` confirms that a completed attempt failed
at least one of those drift conditions. The rejected interval itself was not
included, so it is impossible to identify which particular condition triggered
that attempt from the subsequent 52-sample snapshot alone.

The 0.9615 Pa naive error in the current 52-sample snapshot made noise_ok false,
but the attempt was still collecting. It does not establish the noise error of
the previous completed attempt. A failed complete window was discarded, resetting
its timer; this explains seeing ~1.7 seconds after waiting over 10 seconds.

There was also a real incomplete-window calculation bug: missing block means
were zero and participated in variance and first/second-half subtraction. It
produced the ~28569 Pa error and ~-98968 Pa difference. These values fed
`window_drift_ok`, so that flag was wrong during collection. However, the separate
completeness/elapsed-time gate prevented an incomplete interval from being
accepted or rejected as WINDOW_MEANS_DRIFTING. Thus the bogus diagnostics were
not the cause of an early drift rejection. Complete windows still faced the
unrealistic limits above. Raw-noise calculations did not use the zero blocks.

## Exact algorithm

A fixed 256-entry ring holds compensated pressure and timestamps. It retains
12 complete half-second bins and the current partial bin: approximately 6 to
6.5 seconds at the measured 29.64 Hz rate. There is no dynamic allocation.

Every half-second boundary after the first four complete seconds, evaluate the
latest complete four-second interval. This advances by half a second; failed
candidates leave the ring intact. There is no half-second or one-second difference
acceptance threshold.

A qualifying interval requires:

1. Disarmed and valid stationary IMU throughout the usable interval. Existing
   criteria remain: gyro magnitude on each axis <0.15 rad/s, acceleration
   magnitude within 0.35 m/s^2 of gravity, and fresh valid IMU timing/attitude.
   An invalid IMU frame between pressure frames also breaks continuity.
2. At least 100 candidate pressure samples, four complete elapsed seconds, and
   at least eight usable samples in each of eight complete half-second bins.
   These half-second counts validate coverage, not mean stability.
3. Isolated outliers are identified relative to the candidate median using
   `abs(pressure - median) > max(15 Pa, 6 * 1.4826 * MAD)`.
   At most floor(N/20) samples (5%) may be excluded, and the remaining sample SD
   must be <=15 Pa. This allows a rare spike without accepting a broadly noisy
   distribution. The unmodified raw SD, MAD, inlier SD and exclusion count are
   all reported. `raw_noise_ok` denotes this gross-noise test, not an independent
   hard limit on raw SD including isolated spikes.
4. The two consecutive complete two-second means, excluding the isolated
   outliers, must differ by <=6 Pa in magnitude.

The final reference is the four-second candidate's 20%-trimmed pressure mean
(discard floor(N/5) samples from each sorted tail). Every rejected isolated point
lies in a trimmed tail when the 5% limit passes. The baseline is accepted on the
first qualifying boundary. In particular, it does not wait for the entire ring
to fill or for the 20-second timeout.

Why these thresholds: 15 Pa is about 2.1 times the measured 7.0792 Pa raw SD,
providing a gross-instability guard instead of imposing centimetre-level sample
precision. The 6 Pa two-second difference is about 1.74 times the measured
3.4415 Pa maximum, with headroom for stationary noise. The six-sigma MAD test and
5% cap reject rare isolated spikes without letting that mechanism remove large
fractions of a genuinely unstable signal. These are explicit initial hardware-
informed operating bounds, not a claim of a guaranteed altitude accuracy.

The naive standard error is informational only. `block_standard_error` uses only
complete usable non-overlapping two-second blocks in the retained interval, and
requires at least two blocks. `baseline_uncertainty_estimate` is half the absolute
difference between the candidate's two two-second means. Both are descriptive
statistics, not independence-based confidence intervals or additional gates.

Acceptance retains the existing observer transition: height = 0, velocity = 0,
acceleration integration/filter history reset. The baseline then freezes exactly
as before. Bias collection remains runtime-only; discarded attempts reset its
accumulator, and pressure-only candidate failures do not discard it. No observer
gains, physical units, correction equations or filter defaults were changed.

## Retry, continuity and counters

A pressure-noise/drift rejection retains the samples and advances the candidate
at the next complete half-second boundary. Short excursions therefore age out
without repeatedly resetting acquisition. A sustained monotonic drift remains
rejected even when raw SD itself is below the gross-noise limit.

An attempt lasts up to 20 seconds. Timeout starts a new attempt, preserves total
acquisition time and counters, and continues automatically. Motion, invalid IMU,
invalid pressure, a pressure gap >150 ms, or buffer overflow discard the unusable
interval earlier. A repeated motion/invalid indication with no samples left does
not repeatedly increment the discard counter. The next stationary interval must
still supply four complete seconds; data across motion/gaps are never combined.

- `calibration_total_elapsed_s`: time since this calibration started, including
  retries/waiting; freezes at acceptance.
- `calibration_attempt_elapsed_s`: time since the current attempt began.
- `calibration_attempt_count`: first attempt plus timeout/continuity restarts.
- `calibration_rejection_count`: failed complete candidates, discarded nonempty
  intervals, and timeout rejections. This is NOT attempt_count minus one.
- `reject_noise_count`, `reject_window_drift_count`, `reject_imu_motion_count`,
  `reject_insufficient_data_count`: categorized rejection events. IMU-invalid
  interruptions use the motion/IMU counter; invalid/gapped/overflow pressure,
  insufficient coverage and other interruptions use insufficient-data.
- `timeout_count`: explicit 20-second timeout events, also included in the
  applicable rejection category.

Explicit `height_calibrate_ground` / full ground reset starts a new diagnostic
session and clears these calibration-specific counters. Observer lifecycle
counters are unchanged.

## Status and unavailable values

`height_calibration_status` now reports the timers/counters above plus:

- `samples_in_current_window` and `candidate_interval_samples` (retained ring
  versus the actual four-second candidate).
- `complete_0.5s_windows`, `complete_1s_windows`, `complete_2s_windows`.
- Raw pressure mean/SD/MAD, inlier SD, isolated-outlier count, diagnostic naive
  error and complete-block error.
- Latest and preceding COMPLETE half/one-second means and differences.
- `first_complete_2s_mean`, `last_complete_2s_mean`,
  `two_second_mean_difference`, `baseline_uncertainty_estimate`.
- `imu_stationary`, `gyro_stationary`, `accel_stationary`, `enough_samples`,
  `raw_noise_ok`, `long_window_stability_ok`, `imu_stationary_ok`.
- Candidate baseline, current reason, last rejection reason, baseline validity.

Any unavailable statistic prints `N/A`. A first complete one-second window with
a partial second window cannot produce a numeric one-second difference or
complete-two-second error. Raw statistics before four seconds describe available
samples; thereafter they describe the candidate's four complete seconds.
Complete-window counts require time coverage AND usable sample counts. They do
not silently treat missing data as zero. Acquisition may show false readiness
flags while collecting; this is not a rejection until a completed candidate is
evaluated or a real interruption/timeout occurs.

## Tests and build

The deterministic hardware-shaped fixture has mean 98955 Pa, raw SD 7.3494 Pa,
MAD 3 Pa, maximum half-second difference 8 Pa, maximum one-second difference
7 Pa, and zero difference between the two five-second means. It is accepted at
4.0333 seconds. The test checks these statistics, rather than merely labeling a
quiet artificial sequence as realistic. This fixture models the supplied summary;
it is not a replay of raw hardware samples, which were not supplied.

New regressions cover incomplete-window N/A formatting and no false rejection,
sliding retention after excursions, monotonic drift of tens of Pa, the 20-second
retry and separate wall clock, gross noise, isolated spikes, missing-data timeout,
one rejection per motion interruption, between-pressure invalid IMU, timestamp
rollover, and exact zero observer initialization. The previous runaway/observer,
FLOW, PID/mixer/receiver, MSP, sensor and IR regressions remain in the full suite.

Validation completed:

- `pio test -c test/all_native.ini -e native`: 317/317 passing across all 14 suites.
- Height suite after the final C++11 compatibility adjustment: 35/35 passing.
- `python tools/height_replay.py --self-test`: passed; previous observer replay
  remains deterministic and bounded.
- `pio run -e esp32s3`: SUCCESS, 31.365 seconds, no warnings in the final log.
- RAM: 202144 / 327680 bytes (61.7%), +2720 bytes from the previous build.
- Flash: 1030797 / 6553600 bytes (15.7%), +3064 bytes from the previous build.
- No flash/upload command was run. Real-hardware verification remains pending.

Logs: `.pio/ground-sliding-all-tests.log`, `.pio/ground-sliding-tests.log`,
`.pio/ground-sliding-build.log`. The first embedded build exposed a C++11 aggregate
assignment incompatibility; assigning the two fields explicitly fixed it without
changing behavior. The final build and height tests passed afterward.

## Hardware verification (props removed, no automatic tuning)

Keep disarmed and stationary, with FLOW HOLD disabled for bench testing.

```
height_calibrate_ground
height_calibration_status
```

The second command can be used during collection. Before complete blocks exist,
expect N/A, not enormous pressure differences. At about 4 seconds, a qualifying
interval should accept. If a pressure excursion delays acceptance, repeated
status calls should show total/attempt time progressing and retained samples,
not a reset every four seconds. If it still rejects, save status including raw
and inlier SD, outlier count, both two-second means and rejection counters.

After baseline acceptance:

```
height_status
height_observer_capture 10
height_soak 60
height_counters
```

Wait for each capture dump to complete before the next command. Confirm near-zero
stationary height/velocity and zero observer math errors. The previous complete
props-off known-height/step retest guide remains in HEIGHT-OBSERVER-FIX.md.
No hardware success is claimed until this revised acquisition is measured on
this sensor. No firmware was flashed by this task.

## Files changed in this revision

- `lib/Espfc/src/HeightStatistics.h`: bounded sliding acquisition, robust statistics,
  complete-window validity, counters and status formatter.
- `lib/Espfc/src/HeightEstimator.h`: calibration-only reset/continuity integration;
  observer equations remain unchanged.
- `lib/Espfc/src/Cli.h`: new calibration status and acquisition acknowledgement.
- `test/test_height_estimator/test_height_estimator.cpp`: hardware-shaped and
  negative regressions; old low-drift test raised to tens-of-Pa drift to match
  the new documented 6 Pa acceptance boundary.
- `docs/HEIGHT-GROUND-CALIBRATION.md`, `docs/HEIGHT-OBSERVER-FIX.md`,
  `docs/HEIGHT-ESTIMATOR.md`: report and current acquisition documentation.
