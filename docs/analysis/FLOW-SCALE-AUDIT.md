# Historical/current FLOW scale audit ? 2026-10-15

**STILL_UNEXPLAINED.** Historical and current quantities have the same intended
units, but the evidence does not identify a physical or software conversion
factor. Neither candidate is suitable for current runtime use on these trials.
No coefficients, firmware, timing compensation, bias, filters or bench criteria
were changed. No calibration campaign or flight is proposed.

## Inputs and reproducibility

The four original logs were found in `C:/Users/CSOMA-TLAPTOP/Downloads/`:
`roll1.txt`, `roll2.txt`, `pitch1.txt`, `pitch2.txt`. SHA256 hashes are recorded in
`flow-scale-audit-results.json`. The subsequently saved root `bench-results.json`
is reproduced exactly for all four FULL main RMS ratios (maximum difference 0).
Historical primary sessions 01/02/03 were read from the supplied dataset.

Same bench row filter: explicit valid timing, integration coverage, combined gyro
validity and bias; finite values, raw-minus-bias consistency; dominant delta
>=0.002 rad and >=3 times the other axis. No new outcome-dependent rejection.
For each selected row use corrected_x/dRoll or corrected_y/dPitch. Median, MAD,
positive/negative counts and trimmed means are descriptive. Trim floor(n/10)
values from EACH sorted tail (10% nominal); pool rows, not trial means. Small
near-threshold denominators and temporal/physical contamination can produce very
large or opposite-sign ratios. These estimates are not calibration settings.

## Effective dominant gains (counts/radian)

| Trial | n | Median | Trimmed mean | MAD | Negative / positive | Historical / median | Historical / trimmed |
|---|---:|---:|---:|---:|---:|---:|---:|
| roll1.txt | 21 | -912.27 | -1188.76 | 1010.46 | 15 / 6 | 10.077 | 7.733 |
| roll2.txt | 24 | -1390.25 | -1507.01 | 1034.82 | 19 / 5 | 6.612 | 6.100 |
| pitch1.txt | 13 | 467.46 | 928.50 | 442.90 | 1 / 12 | 20.043 | 10.091 |
| pitch2.txt | 13 | 981.34 | -230.33 | 839.68 | 3 / 10 | 9.547 | -40.676 |
| Pooled ROLL | 45 | -1226.20 | -1395.65 | 1142.07 | 34 / 11 | 7.497 | 6.587 |
| Pooled PITCH | 26 | 693.18 | 730.96 | 595.25 | 4 / 22 | 13.516 | 12.818 |

Pooled Roll sign agreement is 34/45 (75.6% negative); Pitch 22/26 (84.6% positive).
Pitch2's trimmed mean is negative despite its positive median: even robust
summaries disagree. The observed 7?9x residual RMS amplification is **not** a
7?9x coefficient conversion. With perfect proportional signals the residual
ratio would be abs(1-Khistorical/Keffective); imperfectly correlated signals do
not even satisfy that simplification. The two axes do not support one stable
conversion factor.

## End-to-end units and provenance

| Quantity | Source evidence | Unit / interpretation |
|---|---|---|
| Raw gyro | `Device/GyroL3g4200d.h::readGyro` | Signed 16-bit sensor register counts |
| Gyro scale | `getGyroScale()` returns 0.070; `GyroSensor::begin` uses `Math::toRad` | Code assumes degrees/s per count, converted once to radians/s per count |
| Aligned/filtered gyro | `GyroSensor::read/filter` multiplies raw by gyroScale, aligns, calibrates and filters | rad/s; filters do not change declared units, but may alter dynamic response |
| Mailbox gyro | `SensorManager::publishMotionImu` copies state.gyro | rad/s, no rescale; observation time, not physical conversion time |
| delta_roll/pitch | `FlowGyroWindow::integrate` sums rate * elapsed_us * 1e-6 | radians over one host FLOW interval |
| FLOW raw | `FlowUart::push`, signedLE bytes 2?3 and 4?5 | Parsed signed counts; optical physical interpretation unproven |
| Duplicate fields | bytes 7?8 and 9?10 | Compared diagnostically, not added/averaged or selected as primary |
| Corrected FLOW | `MotionEstimator::onFlow` | raw minus per-frame bias, still counts; no dt/height normalization |
| Historical capture | `FlowRotationCapture::formatRow/fitRotation` | delta radians and corrected counts, same snapshot; no aggregation in regression rows |
| Historical Python | `analyze_flow_rotation.py::fit`, batch `slope/estimate` | counts regressed against delta_roll_rad/delta_pitch_rad; coefficients counts/rad |

The earlier -9192.99/+9369.13 candidate came from independent dominant-column
slopes, averaged per capture then session, including partial Roll sessions; it
was not a full balanced joint regression. Historical dominance was 5:1 versus
current bench 3:1. This changes dataset selection, not units. The earlier lag
exploration divided delta by dt to interpolate rates and multiplied by target dt
again; that exploratory branch did not generate the zero-lag candidate in use.
No degree conversion, normalized optical velocity, multiple-frame count sum or
extra dt factor appears in the candidate regression.

Historical valid rows in sessions01/02/03 have gyro_dt_s/flow_dt_s exactly 1 in
printed data. Their median FLOW dt is 37.6405/37.6140/37.6510 ms. Their maximum
abs(delta_roll - gyro_roll_rad_s*gyro_dt_s) is 1.32e-9/2.47e-9/2.12e-9 rad.
This verifies internal dimensional consistency, not physical gyro calibration.
Current trial median selected dt is 37.574/37.542/37.596/37.572 ms. All valid
current rows have gyro_covered_us/flow_dt_us=1. Raw/biased counts and runtime
subtraction are consistent to printed float precision (see JSON error fields).

## Concrete implementation differences and limits

The checked-in HEAD fdbd120 used an IMU trapezoidal accumulator reset on each FLOW
update. Current code queries a timestamped history with causal zero-order hold
and explicit boundaries. Both multiply rad/s by seconds, not sample count. HEAD
also inherited the accel publication timestamp; current gyro history uses the
separate gyro-copy timestamp. Parser changes add assembly/batch reliability and
metadata, not signed packet scaling or repeated-field summation. The gyro driver
and GyroSensor source have no working-tree difference from HEAD. Mapping remains
after raw-domain compensation; bias remains subtraction in counts. Latest
bench changes only copied/printed existing values.

Crucially, HEAD is NOT proven to be the binary used by the historical captures.
Their build strings use hash 0000000 and different Oct14 compile times; there
is no exact immutable source/configuration image linked to each log. Current
bench traces also lack a build_info/settings dump. We therefore cannot certify
historical driver registers, actual gyro range, filters, rate settings, sensor
configuration or firmware identity from these files. Historical dt equality is
consistent with explicit windows, so do not claim the older HEAD accumulator was
the historical implementation. Concrete repository differences are not proof
of which version ran on hardware.

## Scale hypotheses tested without firmware modification

| Hypothesis | Mathematical check | Decision |
|---|---|---|
| Degrees vs radians | 180/pi = 57.2958 (or reciprocal .0174533) | Neither 7.497 Roll nor 13.516 Pitch; conversion already occurs once in source |
| FLOW rate ratio | Historical/current median intervals differ by about 0.1?0.3%, not multiples | No factor near 8 |
| Gyro loop / FLOW rate | Nominal 800/25 = 32, not 8; actual consumed observations are not every conversion | Integrator uses elapsed seconds, not sample count; no proven rate multiplier |
| Integration window ratio | Logged gyro duration / FLOW duration = 1, old and new | No 8-period integration in these rows |
| Duplicate packet fields | Would be factor 2 if summed | Code does not sum them |
| Rate substituted for angle | At ~40 ms, 1/dt ~25 s^-1 | Historical rate*dt identity and regressors rule out this analysis error |
| Old trapezoid vs new ZOH / gyro-copy clock | Same units, different boundaries/phase | Can alter transient response; no proven fixed multiplicative conversion |
| Sensor range factor, e.g. 8 | Some register/scale mistakes could numerically resemble a factor | No paired historical/current register evidence; cannot accept merely by numerical resemblance |

These tests exclude simple explanations in the available code/data. They do not
prove the physical gyro sensitivity or sensor-side optical scaling. The current
valid Roll1 trace includes a delta of 0.3565 rad in one frame; validity flags do
not imply small-angle linearity, pure rotation or safe flight validity. The fixed
bench filter was retained as requested; no rows were discarded to improve fits.

## Diagnostic leave-one-trial-out refit

After the audit, fit one no-intercept full 2x2 OLS matrix on three trials and hold
the fourth entirely out. Equal total weight per training trial, equal row weight
within trial. Same fixed dominance/validity selection. No lag adjustment, no
robust reweighting, no coefficient selection from held rows. This is a diagnostic
fit, not the per-row ratio median. Different weighting explains different gains.

| Held trial | kXR | kXP | kYR | kYP | Main RMS ratio | Category |
|---|---:|---:|---:|---:|---:|---|
| roll1.txt | -819.10 | -243.74 | 384.37 | 740.25 | 0.8830 | ROTATION_BENCH_MARGINAL |
| roll2.txt | -553.53 | -232.19 | -59.95 | 725.15 | 0.7122 | ROTATION_BENCH_MARGINAL |
| pitch1.txt | -628.57 | -278.00 | 87.00 | 694.71 | 0.7768 | ROTATION_BENCH_MARGINAL |
| pitch2.txt | -672.92 | -120.76 | 118.92 | 695.81 | 0.6925 | ROTATION_BENCH_MARGINAL |

A: historical FULL fails all four trials with main ratios 8.9661, 7.6834, 7.1596, 8.5244 approximately (use JSON for exact values).
B: scale-corrected historical matrix is NOT evaluated: no conversion was proven.
C: held diagnostic fits reduce main RMS by only about 11.7%, 28.8%, 22.3%, 30.8%.
All remain MARGINAL under unchanged criteria, with unstable cross terms (including
Y<-Roll sign changes). No new firmware coefficients are recommended.

## Decision and next step

Classification: **STILL_UNEXPLAINED**. Same intended units are established in the
available code and logged quantities, but SAME_UNITS_BUT_DATASET_DEPENDENT would
prematurely assign the cause. No demonstrated dimensional error or proven scale
conversion supports the other labels. Historical K is rejected for these current
bench traces; do not use it for FLOW-assisted control or proceed to translation
scale validation yet.

Next: inspect existing build/configuration provenance and any saved gyro range,
rate/filter settings or raw packet/gyro evidence for the historical and current
runs. If provenance is unavailable, one independently measured known-angle gyro
integral check is the narrow discriminating test, not a rotation calibration
campaign: compare accumulated gyro radians to an externally measured rotation,
props off and disarmed. This separates physical gyro scale from optical response;
it cannot by itself establish optical scale. Do not divide K by an empirical
number, change timing, relax criteria or fly. No further timing search was run.

## Reproduction and checks

```
python tools/analyze_flow_scale_audit.py C:/Users/CSOMA-TLAPTOP/Downloads --output docs/analysis/flow-scale-audit-results.json
python tools/test_analyze_flow_scale_audit.py
python tools/test_analyze_flow_rotation_bench.py
```

Scale-audit tests 3/3 PASS; existing bench analyzer tests 5/5 PASS. Only a new
read-only Python analyzer, its tests and analysis artifacts were added; firmware
was unchanged, so no native rebuild or firmware build was required for this audit.
No hardware commands, settings save or upload were executed.

## Known-angle test preparation - 2026-10-15

The independent gyro-angle measurement is now available as
`gyro_angle_test start|status|stop`. See [GYRO-ANGLE-TEST.md](GYRO-ANGLE-TEST.md)
for the exact runtime path, configured range/sensitivity audit, four signed
90-degree trials and validity criteria. No actual angle result exists yet;
STILL_UNEXPLAINED and the translation-stage hold remain unchanged. This follow-up
adds a separate diagnostic observer only, without changing gyro/FLOW processing.
