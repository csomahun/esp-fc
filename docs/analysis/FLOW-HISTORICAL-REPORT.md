# Historical FLOW rotation batch analysis — 2026-10-14

**HISTORICAL_MATRIX_PROVISIONAL.** The dominant Roll→X and Pitch→Y responses are identifiable, but a transferable final four-coefficient matrix is not validated. Both cross coefficients change sign across sessions and their empirical intervals include zero. No settings commands are recommended, executed or saved. No firmware source was changed or flashed.

The frozen zero-lag OLS historical candidate, in counts/radian, is:

```text
K = [[-9193, 189.87], [-233.58, 9369.1]]
```

This is a descriptive historical candidate, not flight calibration. Poor prediction cannot distinguish physical translation, optical errors, timing offset and matrix error from these logs alone. The dataset does not establish which residual component is real translation.

## Method and holdout integrity

The entire session 03 was reserved before fitting; see FLOW-HISTORICAL-METHOD.md. It contributed no thresholds, coefficients, bootstrap draws or latency selection. Final holdout results were inspected only after that method was fixed; subsequent changes added tests and transfer diagnostics, not selection tuning. The two good examples quoted by the user were already known and are not claimed to have been unseen information.

Existing finite/calibrated/timing/gyro/dt/20° gates remain. Corrected values are recomputed per row as raw minus recorded bias. Complete intervals inside segmented active windows only are used. A failed settle does not veto preceding valid Roll rows. Both RMS increments below 0.002 rad/frame define non-training low-excitation data. Axis selection requires |primary|≥0.002 rad/frame and |other|≤0.2|primary|, with ≥10 rows per capture/column. These kinematic criteria were fixed without optical R² optimization. At 40 ms, 0.002 rad corresponds to 0.05 rad/s.

Each column fits both outputs through the origin. Capture estimates have equal weight within a session; session means have equal weight per available column. Huber IRLS is a separate diagnostic (1.345 MAD-scaled sigma; 30 iterations), never substituted silently. Nonzero secondary motion is omitted in the independent-column approximation: a small 5:1 contamination can materially bias a weak cross term. Full 2×2 comparisons expose this limitation.

## Input provenance and session inventory

| Input actually read | SHA256 of original bytes | Matches ZIP |
| --- | --- | --- |
| C:\Users\CSOMA-TLAPTOP\Downloads\flow_rotation_codex_dataset\README_DATASET.md | d85985c934debfaf90757dfc73fb140f479257149bc3921b7f7560d1fd159ead | True |
| C:\Users\CSOMA-TLAPTOP\Downloads\flow_rotation_codex_dataset\reference\FLOW-ROTATION-CONSENSUS-current.md | a0043c7353d526f5c9c2fdb7ce4e4efe411f487025f6bd7ca961a00657977b63 | True |
| C:\Users\CSOMA-TLAPTOP\Downloads\flow_rotation_codex_dataset\primary\01_normal_validated_bias_101933.txt | d29ca5df16f76b24b541a65b7d2f660935c3481e126248174e0fc9feb29c9b0c | True |
| C:\Users\CSOMA-TLAPTOP\Downloads\flow_rotation_codex_dataset\primary\02_normal_validated_bias_111845.txt | e6db841c59a7fccd097c0b6e178de04de8a23b8c7f1618e3b19af1470decc69c | True |
| C:\Users\CSOMA-TLAPTOP\Downloads\flow_rotation_codex_dataset\primary\03_normal_best_axis_examples_112829.txt | a938bf4ff307d5e4d4e9323ab6b0f7f30535167a1e2ba960e660af5da549bccd | True |
| C:\Users\CSOMA-TLAPTOP\Downloads\flow_rotation_codex_dataset\primary\04_segmented_roll_only_validated_bias_120048.txt | 87d4acabdfa22a3a5a6ff23fd34f48b8266511f787fc8912e4e0caf15b483dd5 | True |
| C:\Users\CSOMA-TLAPTOP\Downloads\flow_rotation_codex_dataset\primary\05_segmented_roll_only_validated_bias_124848.txt | 562480bc14ec31b0d66d56674e0432ad10567abd6ccdf162c4ce737fd92bdda6 | True |
| C:\Users\CSOMA-TLAPTOP\Downloads\flow_rotation_codex_dataset\primary\06_latest_fixed_settle_and_segmented_132221.txt | 1af7bb45cfe2898dcab3b1ba7bbce9f8a56aab1206e118007aa611c86b9e6ac5 | True |

README and reference are provenance/documentation, not training observations. JSON session hashes identify decoded normalized text; the hashes above identify exact file bytes. No supplementary or known-bad-bias sessions were used.

| Session | Bias PASS pairs | Raw rows | Complete | Incomplete | Summary-only FIT | Repeated raw blocks |
| --- | --- | --- | --- | --- | --- | --- |
| 01_normal_validated_bias_101933.txt | 1.38/2.13 | 2000 | 8 | 0 | 0 | 0 |
| 02_normal_validated_bias_111845.txt | 5.56/1.41 | 2252 | 9 | 0 | 8 | 0 |
| 03_normal_best_axis_examples_112829.txt | 0.91/-2.68 | 1250 | 5 | 0 | 0 | 0 |
| 04_segmented_roll_only_validated_bias_120048.txt | 0.21/0.19 | 1601 | 0 | 8 | 0 | 0 |
| 05_segmented_roll_only_validated_bias_124848.txt | 3.31/1.69 | 1000 | 0 | 5 | 0 | 0 |
| 06_latest_fixed_settle_and_segmented_132221.txt | 0.32/0.82 | 1352 | 1 | 5 | 0 | 0 |

- 01_normal_validated_bias_101933.txt: build identity # ESPF ESP32S3 v0.0.0 0000000 Oct 14 2026 10:49:43 1.43 8.4.0 201103
- 02_normal_validated_bias_111845.txt: build identity # ESPF ESP32S3 v0.0.0 0000000 Oct 14 2026 12:57:14 1.43 8.4.0 201103; ESPF ESP32S3 v0.0.0 0000000 Oct 14 2026 12:57:14 1.43 8.4.0 201103; compiled=Oct 14 2026 12:59:27
- 03_normal_best_axis_examples_112829.txt: build identity # ESPF ESP32S3 v0.0.0 0000000 Oct 14 2026 12:57:14 1.43 8.4.0 201103
- 04_segmented_roll_only_validated_bias_120048.txt: build identity # ESPF ESP32S3 v0.0.0 0000000 Oct 14 2026 12:57:14 1.43 8.4.0 201103
- 05_segmented_roll_only_validated_bias_124848.txt: build identity # ESPF ESP32S3 v0.0.0 0000000 Oct 14 2026 12:57:14 1.43 8.4.0 201103
- 06_latest_fixed_settle_and_segmented_132221.txt: build identity # ESPF ESP32S3 v0.0.0 0000000 Oct 14 2026 14:58:57 1.43 8.4.0 201103

Repeated history summaries never create captures. Exact raw timestamp/sequence/count/bias blocks are deduplicated within session. Capture IDs are scoped to session, not globally unique across boots. Eight summary-only history entries were not counted as measurements.

## Every capture and row exclusion

R/P are selected dominant-row counts; excitation is RMS rad/frame. Complete refers to acquisition completeness, not fit eligibility. Session 03 is holdout; all other eligible nonstationary rows are training. Low-excitation exclusions are distinct from row validity failures.

| Session / capture | Timestamp interval µs; sequence | Mode / complete | Raw / valid | R/P rows | R/P RMS | Condition | Exclusions |
| --- | --- | --- | --- | --- | --- | --- | --- |
| 01 / interval_217856688 | 217856688–227812919; 5489–5738 | NORMAL/True | 250/246 | 83/10 | 0.012952 / 0.015997 | 3.7016 | {'flow_timing_invalid': 4} |
| 01 / interval_245409163 | 245409163–255365353; 6178–6427 | NORMAL/True | 250/246 | 125/36 | 0.01346 / 0.0094647 | 2.0606 | {'flow_timing_invalid': 4} |
| 01 / interval_285231635 | 285231635–295187916; 7174–7423 | NORMAL/True | 250/250 | 62/72 | 0.010099 / 0.015525 | 2.5384 | {} |
| 01 / interval_312302932 | 312302932–322253884; 7851–8100 | NORMAL/True | 250/244 | 20/85 | 0.014129 / 0.015568 | 2.6525 | {'flow_timing_invalid': 6} |
| 01 / interval_344606790 | 344606790–354563135; 8659–8908 | NORMAL/True | 250/240 | 85/24 | 0.014003 / 0.019262 | 2.4331 | {'flow_timing_invalid': 10} |
| 01 / interval_371195416 | 371195416–381151605; 9324–9573 | NORMAL/True | 250/242 | 105/29 | 0.012563 / 0.0088521 | 2.0208 | {'flow_timing_invalid': 8} |
| 01 / interval_397267233 | 397267233–407223234; 9976–10225 | NORMAL/True | 250/248 | 182/0 | 0.015746 / 0.0023534 | 977.98 | {'flow_timing_invalid': 2} |
| 01 / interval_424974174 | 424974174–434930386; 10669–10918 | NORMAL/True | 250/244 | 106/18 | 0.016869 / 0.015872 | 1.347 | {'flow_timing_invalid': 6} |
| 02 / 197179480 | 197206145–207168630; 4973–5222 | NORMAL/True | 250/246 | 109/26 | 0.010419 / 0.011085 | 1.5213 | {'flow_timing_invalid': 4} |
| 02 / 225662743 | 225677354–235633637; 5685–5934 | NORMAL/True | 250/250 | 94/33 | 0.012374 / 0.0098195 | 1.5939 | {} |
| 02 / 256401563 | 256422437–266379121; 6454–6703 | NORMAL/True | 250/250 | 97/89 | 0.012935 / 0.016913 | 1.7438 | {} |
| 02 / 285100385 | 285134211–295089867; 7172–7421 | NORMAL/True | 250/245 | 78/64 | 0.014609 / 0.022733 | 2.6374 | {'finite_dt_or_attitude_gate': 1, 'flow_timing_invalid': 4} |
| 02 / 315799046 | 315801172–325794872; 7939–8189 | NORMAL/True | 251/237 | 94/17 | 0.014339 / 0.011052 | 1.709 | {'flow_timing_invalid': 14} |
| 02 / 342069007 | 342071174–352064928; 8596–8846 | NORMAL/True | 251/235 | 84/81 | 0.013782 / 0.014825 | 1.1585 | {'flow_timing_invalid': 16} |
| 02 / 366271510 | 366299003–376255820; 9202–9451 | NORMAL/True | 250/222 | 72/64 | 0.012362 / 0.015146 | 1.5023 | {'flow_timing_invalid': 28} |
| 02 / 408515150 | 408523716–418479850; 10258–10507 | NORMAL/True | 250/248 | 90/66 | 0.012353 / 0.013262 | 1.1674 | {'flow_timing_invalid': 2} |
| 02 / 437405266 | 437432479–447388647; 10981–11230 | NORMAL/True | 250/246 | 70/69 | 0.012305 / 0.014557 | 1.4002 | {'flow_timing_invalid': 4} |
| 03 / 113950775 | 113971699–123923033; 2891–3140 | NORMAL/True | 250/250 | 81/74 | 0.013883 / 0.015887 | 1.3114 | {}; holdout |
| 03 / 144642011 | 144675454–154632018; 3659–3908 | NORMAL/True | 250/244 | 81/79 | 0.015131 / 0.01668 | 1.2217 | {'flow_timing_invalid': 6}; holdout |
| 03 / 174914611 | 174942596–184899231; 4416–4665 | NORMAL/True | 250/246 | 64/67 | 0.015064 / 0.020104 | 1.8151 | {'flow_timing_invalid': 4}; holdout |
| 03 / 209240766 | 209249205–219205455; 5274–5523 | NORMAL/True | 250/242 | 54/98 | 0.012388 / 0.020258 | 2.7975 | {'flow_timing_invalid': 8}; holdout |
| 03 / 237591941 | 237600441–247550439; 5983–6232 | NORMAL/True | 250/248 | 49/77 | 0.0087813 / 0.011491 | 1.7692 | {'flow_timing_invalid': 2}; holdout |
| 04 / 177840286 | 177855724–185813610; 4489–4688 | SEGMENTED/False | 200/74 | 47/0 | 0.012613 / 0.002129 | 478.42 | {'ignored_phase_or_crossing_interval': 126} |
| 04 / 205890253 | 205923708–213881144; 5191–5390 | SEGMENTED/False | 200/74 | 42/0 | 0.01311 / 0.0019936 | 389.15 | {'ignored_phase_or_crossing_interval': 126} |
| 04 / 236467642 | 236470173–244426138; 5955–6154 | SEGMENTED/False | 200/74 | 48/0 | 0.017735 / 0.0029881 | 712.02 | {'ignored_phase_or_crossing_interval': 126} |
| 04 / 261316512 | 261343661–269301083; 6577–6776 | SEGMENTED/False | 200/74 | 39/0 | 0.016752 / 0.0029058 | 540.05 | {'ignored_phase_or_crossing_interval': 126} |
| 04 / 286564052 | 286572326–294532877; 7208–7407 | SEGMENTED/False | 200/74 | 39/0 | 0.015521 / 0.0024831 | 590.44 | {'ignored_phase_or_crossing_interval': 126} |
| 04 / 311045188 | 311078706–319041126; 7821–8020 | SEGMENTED/False | 200/68 | 48/0 | 0.018597 / 0.0028766 | 417.34 | {'ignored_phase_or_crossing_interval': 129, 'flow_timing_invalid': 3} |
| 04 / 338947780 | 338949754–346944851; 8518–8718 | SEGMENTED/False | 201/74 | 19/0 | 0.013662 / 0.0021958 | 418.34 | {'ignored_phase_or_crossing_interval': 127} |
| 04 / 363510123 | 363543825–371496075; 9133–9332 | SEGMENTED/False | 200/70 | 46/0 | 0.020404 / 0.0034724 | 690.22 | {'ignored_phase_or_crossing_interval': 128, 'flow_timing_invalid': 2} |
| 05 / 118503773 | 118537175–126499989; 3006–3205 | SEGMENTED/False | 200/60 | 38/0 | 0.027168 / 0.02037 | 2.0486 | {'ignored_phase_or_crossing_interval': 129, 'flow_timing_invalid': 2, 'finite_dt_or_attitude_gate': 9} |
| 05 / 146658731 | 146692097–154643707; 3710–3909 | SEGMENTED/False | 200/68 | 51/0 | 0.028516 / 0.0045685 | 246.4 | {'ignored_phase_or_crossing_interval': 127, 'flow_timing_invalid': 1, 'finite_dt_or_attitude_gate': 4} |
| 05 / 180362868 | 180395835–188352285; 4553–4752 | SEGMENTED/False | 200/62 | 4/0 | 0.017496 / 0.033947 | 3.9286 | {'ignored_phase_or_crossing_interval': 126, 'finite_dt_or_attitude_gate': 12} |
| 05 / 202679436 | 202706233–210664677; 5111–5310 | SEGMENTED/False | 200/73 | 55/0 | 0.0317 / 0.0051419 | 280.88 | {'ignored_phase_or_crossing_interval': 126, 'flow_timing_invalid': 1} |
| 05 / 224943745 | 224977213–232933429; 5668–5867 | SEGMENTED/False | 200/72 | 0/0 | 0.00027509 / 0.000101 | 9.2415 | {'ignored_phase_or_crossing_interval': 127, 'flow_timing_invalid': 1}; low-excitation: no training |
| 06 / 190842408 | 190856184–204812449; 4814–5163 | SEGMENTED/True | 350/140 | 0/0 | 0.00023289 / 9.8882e-05 | 5.6963 | {'ignored_phase_or_crossing_interval': 206, 'flow_timing_invalid': 4}; low-excitation: no training |
| 06 / 289854137 | 289856228–297850004; 7290–7490 | SEGMENTED/False | 201/68 | 38/0 | 0.017526 / 0.0033186 | 191.09 | {'ignored_phase_or_crossing_interval': 127, 'finite_dt_or_attitude_gate': 6} |
| 06 / 320205227 | 320244885–328198760; 8050–8249 | SEGMENTED/False | 200/65 | 34/0 | 0.023373 / 0.013941 | 4.8513 | {'ignored_phase_or_crossing_interval': 127, 'finite_dt_or_attitude_gate': 7, 'flow_timing_invalid': 1} |
| 06 / 345905499 | 345914003–353869965; 8692–8891 | SEGMENTED/False | 200/74 | 55/0 | 0.025613 / 0.0040452 | 81.533 | {'ignored_phase_or_crossing_interval': 126} |
| 06 / 374080163 | 374101209–382058729; 9397–9596 | SEGMENTED/False | 200/72 | 46/0 | 0.021217 / 0.0033742 | 400.67 | {'ignored_phase_or_crossing_interval': 127, 'flow_timing_invalid': 1} |
| 06 / 399769409 | 399771306–407768762; 10039–10239 | SEGMENTED/False | 201/74 | 57/0 | 0.023513 / 0.0040319 | 240.99 | {'ignored_phase_or_crossing_interval': 127} |

For INCOMPLETE summaries no firmware condition exists. Raw partial 2×2 condition can be computed but is not a Pitch estimate. Every active row is counted once in the first applicable exclusion category; ignored transfer/settle rows are not rejected optical observations.

## Bias reconstruction and firmware parity

Correction disagreements: 0; maximum absolute printed-vs-reconstructed discrepancy: 6.00600001e-05 counts. Tolerance=max(0.0001, 2e-6×|corrected|). Different boots keep their own PASS-validated bias; no global intercept was fitted.

| Complete capture | Recomputed 2×2 | Condition | max coefficient difference | ΔR² X/Y |
| --- | --- | --- | --- | --- |
| 01/interval_217856688 | [[-9875.7, -614.83], [-1387.2, 9119.9]] | 3.7016 | 2.1351e-05 | -1.0377e-08 / -4.1708e-08 |
| 01/interval_245409163 | [[-11146, -2046.6], [-1183, 9026.5]] | 2.0606 | 3.5458e-05 | 3.561e-08 / 1.4545e-09 |
| 01/interval_285231635 | [[-8872.2, -703.6], [-953.01, 8275.8]] | 2.5384 | 1.9813e-05 | 2.8769e-08 / 6.4069e-09 |
| 01/interval_312302932 | [[-8851.8, -753.29], [-1323.5, 9187.6]] | 2.6525 | 2.4243e-05 | -3.6535e-08 / -2.5371e-09 |
| 01/interval_344606790 | [[-8716.1, -898.63], [-1010.8, 7952.9]] | 2.4331 | 1.4502e-05 | 1.3096e-08 / -3.762e-08 |
| 01/interval_371195416 | [[-9749.4, -1130], [-1495.8, 11183]] | 2.0208 | 2.8749e-05 | 3.4842e-08 / 2.0654e-09 |
| 01/interval_397267233 | [[-11263, 9804.3], [-571.97, 4390.6]] | 977.98 | 11263 | 0.55197 / 0.024754 |
| 01/interval_424974174 | [[-7970.5, -574.7], [-1295, 8381.2]] | 1.347 | 8.6269e-06 | -1.6232e-08 / 4.5831e-08 |
| 02/197179480 | [[-12396, -2514.3], [-1502, 10691]] | 1.5213 | 3.9499e-05 | -2.5986e-08 / -4.371e-08 |
| 02/225662743 | [[-10638, -1730.6], [-1706.3, 11316]] | 1.5939 | 7.5496e-05 | -4.6138e-08 / -3.4757e-08 |
| 02/256401563 | [[-10120, -713.73], [-1644.7, 6674.7]] | 1.7438 | 3.5188e-05 | 1.2008e-08 / 5.928e-10 |
| 02/285100385 | [[-8979.4, -719.96], [-635.42, 3999.5]] | 2.6374 | 4.121e-05 | 3.3524e-08 / -1.9956e-08 |
| 02/315799046 | [[-10268, -1324.3], [-1769, 9737.4]] | 1.709 | 5.1416e-05 | -3.0426e-08 / 2.0765e-08 |
| 02/342069007 | [[-9395.7, -1184.1], [-1344.3, 8681.6]] | 1.1585 | 1.7975e-05 | 2.4979e-08 / -2.8867e-08 |
| 02/366271510 | [[-8166.6, -1331.3], [-2314, 9711.9]] | 1.5023 | 3.0112e-05 | -4.1799e-08 / -2.3711e-08 |
| 02/408515150 | [[-9550.8, -948.15], [-1438.6, 8108.5]] | 1.1674 | 4.915e-05 | 4.4463e-08 / -3.6743e-08 |
| 02/437405266 | [[-8169.6, -667.54], [-1286, 6949.2]] | 1.4002 | 1.1848e-05 | -1.3265e-09 / -1.0295e-08 |
| 03/113950775 | [[-8902.5, 602.58], [-1742.4, 9163.8]] | 1.3114 | 1.5307e-05 | -1.6616e-08 / 4.2909e-08 |
| 03/144642011 | [[-9007.5, 973.74], [-1958.5, 10429]] | 1.2217 | 6.788e-05 | 9.6402e-09 / -3.5566e-08 |
| 03/174914611 | [[-7745.3, 2671.3], [-1158.7, 6668.2]] | 1.8151 | 1.2854e-05 | -4.2675e-08 / -1.7834e-08 |
| 03/209240766 | [[-11193, 429.23], [-527.92, 7665.4]] | 2.7975 | 5.7717e-05 | 3.6737e-08 / 8.1711e-09 |
| 03/237591941 | [[-11401, -1595], [-1705.9, 11497]] | 1.7692 | 4.5053e-05 | -1.5072e-08 / -4.4303e-08 |
| 06/190842408 | [[1477.1, -141.27], [3301, 2519.7]] | 5.6963 | 9.3568e-05 | 8.8021e-10 / -3.2224e-09 |

Session 01 interval_397267233 has condition≈977.978: firmware stopped before coefficient calculation and printed zero placeholders. Its unconstrained offline fit therefore differs by ≈11263; this is not a parser disagreement. Other complete fits agree to <0.0001 counts/radian and <5e-8 R². Raw independent-column evidence remains usable under the explicit offline method; the rejected full matrix is never used as training data.

## Independent columns, session consistency and uncertainty

| Session | k_x_roll | k_x_pitch | k_y_roll | k_y_pitch |
| --- | --- | --- | --- | --- |
| 01_normal_validated_bias_101933.txt | -9151.8 | 381.62 | -162.86 | 9309.3 |
| 02_normal_validated_bias_111845.txt | -10031 | -1.8762 | -190.59 | 9428.9 |
| 04_segmented_roll_only_validated_bias_120048.txt | -10577 | unavailable | 208.11 | unavailable |
| 05_segmented_roll_only_validated_bias_124848.txt | -7349 | unavailable | -385.88 | unavailable |
| 06_latest_fixed_settle_and_segmented_132221.txt | -8857 | unavailable | -636.67 | unavailable |

Session 03 remains excluded. Its independent coefficients are deliberately not fitted after opening the holdout. Only sessions 01 and 02 identify the Pitch column; sessions 04–06 contribute Roll evidence only.

| Coefficient | N sessions | Median | Mean | MAD | SD | CV | Min/max | Same sign |
| --- | --- | --- | --- | --- | --- | --- | --- | --- |
| k_x_roll | 5 | -9151.8 | -9193 | 878.87 | 1107.3 | 0.12045 | -10577 / -7349 | True |
| k_x_pitch | 2 | 189.87 | 189.87 | 191.75 | 191.75 | 1.0099 | -1.8762 / 381.62 | False |
| k_y_roll | 5 | -190.59 | -233.58 | 195.29 | 278.43 | 1.192 | -636.67 / 208.11 | False |
| k_y_pitch | 2 | 9369.1 | 9369.1 | 59.82 | 59.82 | 0.0063848 | 9309.3 / 9428.9 | True |

| Coefficient | OLS | Huber | Huber−OLS | Hierarchical 95% empirical interval |
| --- | --- | --- | --- | --- |
| k_x_roll | -9193 | -9874.9 | -681.86 | -10206 / -8180.5 |
| k_x_pitch | 189.87 | 224.83 | 34.958 | -166.77 / 687.13 |
| k_y_roll | -233.58 | -127.43 | 106.15 | -477.21 / 33.485 |
| k_y_pitch | 9369.1 | 9890.4 | 521.28 | 8311.5 / 10521 |

Bootstrap: 400 draws, seed 271828, resample sessions then captures, no IID-row assumption. 47 draws had no identifiable Pitch column and were omitted; intervals are conditional on identifiable draws, not full uncertainty bounds. Only two Pitch sessions make tail estimates fragile. They do not include systematic translation or latency error.

| Session | Column | Captures | 95% interval X coefficient | 95% interval Y coefficient |
| --- | --- | --- | --- | --- |
| 01 | Roll | 8 | -10227 / -8055.5 | -399.84 / 48.624 |
| 01 | Pitch | 7 | -18.75 / 890.54 | 8185.2 / 10588 |
| 02 | Roll | 9 | -10865 / -9240.4 | -418.35 / 7.6341 |
| 02 | Pitch | 9 | -267.15 / 249.32 | 7791.8 / 11201 |
| 04 | Roll | 8 | -11180 / -9965.9 | 22.481 / 374.51 |
| 05 | Roll | 3 | -7903.3 / -7045 | -460.79 / -302.94 |
| 06 | Roll | 5 | -9458.9 / -8403.6 | -936.18 / -318.08 |

These per-session intervals resample complete capture estimates for the selected column, including valid partial Roll captures, with fixed session context.

## Full pooled diagnostics and threshold sensitivity

| Estimator | K counts/radian |
| --- | --- |
| Independent-column OLS | [[-9193, 189.87], [-233.58, 9369.1]] |
| Independent-column Huber | [[-9874.9, 224.83], [-127.43, 9890.4]] |
| Full 2×2 all-row weighted | [[-9075.9, -880.58], [-1443.2, 7578.1]] |
| Full 2×2 equal session/capture weight | [[-8324.2, -752.64], [-1461.8, 6509.4]] |

All-row pooling weights long captures more and includes mixed-motion rows; balanced full regression weights each row by 1/(session capture count × capture row count). Neither is the selected candidate. Differences in cross terms warn about omitted secondary motion and translation/model contamination.

| Other/primary maximum | Primary floor rad/frame | K |
| --- | --- | --- |
| 0.1 | 0.001 | [[-9280.4, -349.36], [-158.35, 9705]] |
| 0.1 | 0.002 | [[-9068.9, -345.92], [-237.62, 9706.9]] |
| 0.1 | 0.004 | [[-8442.2, -348.78], [-344.04, 9756.8]] |
| 0.2 | 0.001 | [[-9193.2, 189.56], [-233.53, 9368.1]] |
| 0.2 | 0.002 | [[-9193, 189.87], [-233.58, 9369.1]] |
| 0.2 | 0.004 | [[-9189.5, 68.814], [-235.1, 9572]] |
| 0.3 | 0.001 | [[-9306.2, 474.21], [-236.78, 9150]] |
| 0.3 | 0.002 | [[-9305.2, 475.18], [-236.93, 9151.4]] |
| 0.3 | 0.004 | [[-9302.3, 473], [-238.91, 9155.6]] |

| Training |increment| distribution | Median | p95 | p99 | Max |
| --- | --- | --- | --- | --- |
| delta_roll_rad | 0.0063298 | 0.032201 | 0.041905 | 0.063107 |
| delta_pitch_rad | 0.0029444 | 0.033625 | 0.046364 | 0.13205 |

## Leave-one-complete-capture-out

| Held out | Capture | n | R² X/Y | RMS X/Y counts | Roll subset R² X/Y | Pitch subset R² X/Y |
| --- | --- | --- | --- | --- | --- | --- |
| ['01_normal_validated_bias_101933.txt', 'interval_217856688'] | interval_217856688 | 246 | 0.75074 / 0.56266 | 70.424 / 137.49 | 0.74512 / -0.26371 | 0.39627 / 0.053495 |
| ['01_normal_validated_bias_101933.txt', 'interval_245409163'] | interval_245409163 | 246 | 0.603 / 0.59115 | 120.21 / 69.912 | 0.63777 / -0.5516 | -0.87057 / 0.70191 |
| ['01_normal_validated_bias_101933.txt', 'interval_285231635'] | interval_285231635 | 250 | 0.58836 / 0.55113 | 72.577 / 116.58 | 0.66863 / -0.60523 | -0.38092 / 0.73129 |
| ['01_normal_validated_bias_101933.txt', 'interval_312302932'] | interval_312302932 | 244 | 0.68271 / 0.73752 | 81.059 / 90.032 | 0.085299 / 0.10476 | -1.1465 / 0.81438 |
| ['01_normal_validated_bias_101933.txt', 'interval_344606790'] | interval_344606790 | 240 | 0.55926 / 0.66241 | 102.7 / 110.87 | 0.59429 / -0.7123 | -0.22634 / 0.51116 |
| ['01_normal_validated_bias_101933.txt', 'interval_371195416'] | interval_371195416 | 242 | 0.65008 / 0.68781 | 89.544 / 65.128 | 0.67176 / -1.6459 | -0.1173 / 0.84068 |
| ['01_normal_validated_bias_101933.txt', 'interval_397267233'] | interval_397267233 | 248 | 0.54868 / -1.5879 | 140.09 / 21.359 | 0.56768 / -1.7389 | unavailable / unavailable |
| ['01_normal_validated_bias_101933.txt', 'interval_424974174'] | interval_424974174 | 244 | 0.44584 / 0.57203 | 145.92 / 117.65 | 0.46537 / -2.1881 | -0.38816 / 0.81794 |
| ['02_normal_validated_bias_111845.txt', '197179480'] | 197179480 | 246 | 0.66163 / 0.69823 | 85.454 / 79.015 | 0.71792 / -0.39147 | -0.4397 / 0.75551 |
| ['02_normal_validated_bias_111845.txt', '225662743'] | 225662743 | 250 | 0.64918 / 0.76879 | 95.914 / 59.692 | 0.73813 / -0.5117 | -0.62353 / 0.817 |
| ['02_normal_validated_bias_111845.txt', '256401563'] | 256401563 | 250 | 0.42447 / 0.28977 | 150.54 / 158.07 | 0.5268 / -0.21028 | -0.053962 / 0.45822 |
| ['02_normal_validated_bias_111845.txt', '285100385'] | 285100385 | 245 | 0.48984 / -0.26409 | 129.77 / 190.09 | 0.67303 / -0.22732 | -0.62592 / 0.13861 |
| ['02_normal_validated_bias_111845.txt', '315799046'] | 315799046 | 237 | 0.58414 / 0.56579 | 122.64 / 95.088 | 0.61573 / -0.3227 | -0.22306 / 0.72939 |
| ['02_normal_validated_bias_111845.txt', '342069007'] | 342069007 | 235 | 0.48374 / 0.28006 | 133.46 / 201.1 | 0.49352 / -0.2182 | -1.173 / 0.2948 |
| ['02_normal_validated_bias_111845.txt', '366271510'] | 366271510 | 222 | 0.53445 / 0.34286 | 92.757 / 199.78 | 0.64467 / -0.34771 | -0.61001 / 0.38701 |
| ['02_normal_validated_bias_111845.txt', '408515150'] | 408515150 | 248 | 0.62481 / 0.55333 | 90.44 / 94.889 | 0.71782 / -0.31978 | -0.073791 / 0.6415 |
| ['02_normal_validated_bias_111845.txt', '437405266'] | 437405266 | 246 | 0.55266 / 0.53209 | 86.56 / 88.6 | 0.71503 / -0.31867 | -0.12535 / 0.67697 |

X: median R²=0.58414; p10=0.46858; worst=0.42447 (02/256401563); median RMS=95.914.

Y: median R²=0.56266; p10=0.062401; worst=-1.5879 (01/interval_397267233); median RMS=95.088.

## Leave-one-session-out

| Held out | Capture | n | R² X/Y | RMS X/Y counts | Roll subset R² X/Y | Pitch subset R² X/Y |
| --- | --- | --- | --- | --- | --- | --- |
| 01_normal_validated_bias_101933.txt | interval_217856688 | 246 | 0.75153 / 0.56249 | 70.313 / 137.52 | 0.74575 / -0.24954 | 0.39348 / 0.054702 |
| 01_normal_validated_bias_101933.txt | interval_245409163 | 246 | 0.6074 / 0.59099 | 119.54 / 69.925 | 0.64061 / -0.54919 | -0.67437 / 0.7021 |
| 01_normal_validated_bias_101933.txt | interval_285231635 | 250 | 0.59457 / 0.55126 | 72.028 / 116.57 | 0.66861 / -0.59099 | -0.20167 / 0.73132 |
| 01_normal_validated_bias_101933.txt | interval_312302932 | 244 | 0.68874 / 0.73831 | 80.284 / 89.896 | 0.09164 / 0.10496 | -0.74381 / 0.8143 |
| 01_normal_validated_bias_101933.txt | interval_344606790 | 240 | 0.56509 / 0.66398 | 102.02 / 110.61 | 0.59414 / -0.69425 | -0.21464 / 0.51263 |
| 01_normal_validated_bias_101933.txt | interval_371195416 | 242 | 0.65248 / 0.69483 | 89.237 / 64.392 | 0.67256 / -1.7404 | -0.041569 / 0.85213 |
| 01_normal_validated_bias_101933.txt | interval_397267233 | 248 | 0.54912 / -1.5804 | 140.02 / 21.328 | 0.56823 / -1.73 | unavailable / unavailable |
| 01_normal_validated_bias_101933.txt | interval_424974174 | 244 | 0.44881 / 0.57038 | 145.52 / 117.88 | 0.46519 / -2.1946 | -0.29363 / 0.82089 |
| 02_normal_validated_bias_111845.txt | 197179480 | 246 | 0.65432 / 0.70047 | 86.373 / 78.72 | 0.71211 / -0.39596 | -0.53408 / 0.75898 |
| 02_normal_validated_bias_111845.txt | 225662743 | 250 | 0.64268 / 0.77252 | 96.797 / 59.208 | 0.73303 / -0.52843 | -0.81035 / 0.82239 |
| 02_normal_validated_bias_111845.txt | 256401563 | 250 | 0.41981 / 0.29862 | 151.15 / 157.08 | 0.52388 / -0.19713 | -0.13096 / 0.46848 |
| 02_normal_validated_bias_111845.txt | 285100385 | 245 | 0.48444 / -0.2021 | 130.46 / 185.37 | 0.67062 / -0.20437 | -0.74215 / 0.18002 |
| 02_normal_validated_bias_111845.txt | 315799046 | 237 | 0.57988 / 0.5676 | 123.26 / 94.89 | 0.61123 / -0.33039 | -0.33484 / 0.73742 |
| 02_normal_validated_bias_111845.txt | 342069007 | 235 | 0.47945 / 0.28065 | 134.01 / 201.02 | 0.49184 / -0.21084 | -1.4055 / 0.29525 |
| 02_normal_validated_bias_111845.txt | 366271510 | 222 | 0.53178 / 0.34309 | 93.023 / 199.74 | 0.64874 / -0.33368 | -0.75884 / 0.38688 |
| 02_normal_validated_bias_111845.txt | 408515150 | 248 | 0.61898 / 0.55605 | 91.139 / 94.6 | 0.71683 / -0.30815 | -0.15718 / 0.64363 |
| 02_normal_validated_bias_111845.txt | 437405266 | 246 | 0.55181 / 0.54489 | 86.643 / 87.38 | 0.71864 / -0.2981 | -0.19872 / 0.69143 |
| 04_segmented_roll_only_validated_bias_120048.txt | 177840286 | 74 | 0.83301 / -0.8823 | 64.984 / 14.304 | 0.85274 / -1.1948 | unavailable / unavailable |
| 04_segmented_roll_only_validated_bias_120048.txt | 205890253 | 74 | 0.79838 / -0.56988 | 71.825 / 28.22 | 0.80469 / -0.49878 | unavailable / unavailable |
| 04_segmented_roll_only_validated_bias_120048.txt | 236467642 | 74 | 0.82618 / -0.72252 | 87.147 / 28.168 | 0.84314 / -0.53436 | unavailable / unavailable |
| 04_segmented_roll_only_validated_bias_120048.txt | 261316512 | 74 | 0.73266 / 0.021886 | 107.43 / 19.044 | 0.72692 / 0.069235 | unavailable / unavailable |
| 04_segmented_roll_only_validated_bias_120048.txt | 286564052 | 74 | 0.6061 / -1.1412 | 121.59 / 21.957 | 0.59133 / -1.0841 | unavailable / unavailable |
| 04_segmented_roll_only_validated_bias_120048.txt | 311045188 | 68 | 0.68089 / -0.65731 | 135.43 / 27.893 | 0.6943 / -0.85409 | unavailable / unavailable |
| 04_segmented_roll_only_validated_bias_120048.txt | 338947780 | 74 | 0.6788 / -1.4704 | 82.147 / 18.196 | 0.63142 / -0.76649 | unavailable / unavailable |
| 04_segmented_roll_only_validated_bias_120048.txt | 363510123 | 70 | 0.76024 / -0.54135 | 116.65 / 27.036 | 0.82954 / -0.49072 | unavailable / unavailable |
| 05_segmented_roll_only_validated_bias_124848.txt | 118503773 | 60 | 0.49138 / -0.0088119 | 197.45 / 124.13 | 0.58484 / -3.0156 | unavailable / unavailable |
| 05_segmented_roll_only_validated_bias_124848.txt | 146658731 | 68 | 0.3204 / -1.8355 | 279.95 / 58.021 | 0.30067 / -2.1563 | unavailable / unavailable |
| 05_segmented_roll_only_validated_bias_124848.txt | 180362868 | 62 | -1.5381 / 0.14118 | 168.01 / 299.45 | -1.6028 / -0.68065 | unavailable / unavailable |
| 05_segmented_roll_only_validated_bias_124848.txt | 202679436 | 73 | 0.36649 / -2.3843 | 277.26 / 58.43 | 0.35455 / -2.2259 | unavailable / unavailable |
| 06_latest_fixed_settle_and_segmented_132221.txt | 289854137 | 68 | 0.47194 / -0.66684 | 177.48 / 58.289 | 0.38333 / -0.77268 | unavailable / unavailable |
| 06_latest_fixed_settle_and_segmented_132221.txt | 320205227 | 65 | 0.35869 / -2.1353 | 240.18 / 113.75 | 0.31995 / -0.78905 | unavailable / unavailable |
| 06_latest_fixed_settle_and_segmented_132221.txt | 345905499 | 74 | 0.7901 / -1.1125 | 110.19 / 57.648 | 0.80632 / -1.0978 | unavailable / unavailable |
| 06_latest_fixed_settle_and_segmented_132221.txt | 374080163 | 72 | 0.83367 / -1.4972 | 95.821 / 36.375 | 0.87094 / -1.3854 | unavailable / unavailable |
| 06_latest_fixed_settle_and_segmented_132221.txt | 399769409 | 74 | 0.8063 / -1.9934 | 99.842 / 50.667 | 0.79256 / -1.5355 | unavailable / unavailable |

X: median R²=0.60675; p10=0.38249; worst=-1.5381 (05/180362868); median RMS=108.81.

Y: median R²=0.0065368; p10=-1.759; worst=-2.3843 (05/202679436); median RMS=67.158.

LOSO evaluates valid partial Roll rows as well; whole means all usable rows in that recording, not an imaginary complete Pitch experiment. A weak unexcited channel may have low/negative R² with modest RMS. Session 03 is never CV training. Exact fold matrices and subset RMS are retained in JSON.

## Bounded timing-offset diagnostic

| Lag ms | Mean session-balanced fitted R² | Session scores |
| --- | --- | --- |
| -80 | 0.23584 | {'01_normal_validated_bias_101933.txt': 0.24371493736665317, '02_normal_validated_bias_111845.txt': 0.22795784491640933} |
| -70 | 0.27703 | {'01_normal_validated_bias_101933.txt': 0.2863183617867667, '02_normal_validated_bias_111845.txt': 0.2677471255830852} |
| -60 | 0.31963 | {'01_normal_validated_bias_101933.txt': 0.33053800039049863, '02_normal_validated_bias_111845.txt': 0.3087143636119283} |
| -50 | 0.36121 | {'01_normal_validated_bias_101933.txt': 0.37394277916594865, '02_normal_validated_bias_111845.txt': 0.3484844968189101} |
| -40 | 0.40074 | {'01_normal_validated_bias_101933.txt': 0.415454155910124, '02_normal_validated_bias_111845.txt': 0.3860162521704033} |
| -30 | 0.4484 | {'01_normal_validated_bias_101933.txt': 0.4657218630365876, '02_normal_validated_bias_111845.txt': 0.43108606465960114} |
| -20 | 0.49437 | {'01_normal_validated_bias_101933.txt': 0.5142968935270454, '02_normal_validated_bias_111845.txt': 0.4744416683879208} |
| -10 | 0.53593 | {'01_normal_validated_bias_101933.txt': 0.5583479903145147, '02_normal_validated_bias_111845.txt': 0.5135147678190038} |
| 0 | 0.57142 | {'01_normal_validated_bias_101933.txt': 0.5960664340820025, '02_normal_validated_bias_111845.txt': 0.5467722198896663} |
| 10 | 0.6132 | {'01_normal_validated_bias_101933.txt': 0.6397152386121939, '02_normal_validated_bias_111845.txt': 0.5866923722624613} |
| 20 | 0.6492 | {'01_normal_validated_bias_101933.txt': 0.6776023616347676, '02_normal_validated_bias_111845.txt': 0.6207978579810632} |
| 30 | 0.67694 | {'01_normal_validated_bias_101933.txt': 0.7065731188023923, '02_normal_validated_bias_111845.txt': 0.6473109286549629} |
| 40 | 0.69521 | {'01_normal_validated_bias_101933.txt': 0.725171442088417, '02_normal_validated_bias_111845.txt': 0.665244849341588} |
| 50 | 0.71011 | {'01_normal_validated_bias_101933.txt': 0.7391363354882826, '02_normal_validated_bias_111845.txt': 0.6810788608370151} |
| 60 | 0.71576 | {'01_normal_validated_bias_101933.txt': 0.7427934131040791, '02_normal_validated_bias_111845.txt': 0.6887172759946181} |
| 70 | 0.71114 | {'01_normal_validated_bias_101933.txt': 0.7352474531109917, '02_normal_validated_bias_111845.txt': 0.6870288270041329} |
| 80 | 0.69808 | {'01_normal_validated_bias_101933.txt': 0.7190335180458797, '02_normal_validated_bias_111845.txt': 0.6771310693502808} |

Best common lag=60 ms; zero=0.57142, best=0.71576, improvement=0.14434. Positive lag uses earlier gyro. Only complete normal training captures enter the sweep.

| Session/capture | K at zero lag | K at best common lag | R² zero | R² best |
| --- | --- | --- | --- | --- |
| 01/interval_217856688 | [[-9900.6, -629.5], [-1371.3, 9128.4]] | [[-11349, -1259.9], [-1432, 9977.2]] | 0.75833 / 0.56641 | 0.93716 / 0.66869 |
| 01/interval_245409163 | [[-11144, -2056.3], [-1216.3, 9293.1]] | [[-12570, -2212.9], [-1637.6, 11068]] | 0.63872 / 0.66945 | 0.78058 / 0.91592 |
| 01/interval_285231635 | [[-8874, -676.65], [-957.53, 8374.5]] | [[-10452, -710.19], [-1855.4, 9956.6]] | 0.60616 / 0.56185 | 0.81611 / 0.78235 |
| 01/interval_312302932 | [[-8840.6, -717.64], [-1245.5, 9377.2]] | [[-9764.7, -863.86], [-1570.9, 9778]] | 0.69993 / 0.7849 | 0.82371 / 0.863 |
| 01/interval_344606790 | [[-8754.1, -895.49], [-1005.3, 7976.3]] | [[-10015, -1038.1], [-1319, 8939.4]] | 0.57599 / 0.67793 | 0.72949 / 0.83177 |
| 01/interval_371195416 | [[-9753.8, -1105.1], [-1492, 11162]] | [[-10554, -991.65], [-1779.1, 12336]] | 0.65932 / 0.72763 | 0.76949 / 0.85799 |
| 01/interval_397267233 | [[-11330, 10487], [-577.11, 4496.5]] | [[-12880, 13546], [-1626.4, 11787]] | 0.54206 / 0.031121 | 0.66684 / 0.14592 |
| 01/interval_424974174 | [[-7972.9, -611.29], [-1306, 8225.4]] | [[-9153.3, -614.15], [-1655, 9281.8]] | 0.46386 / 0.5734 | 0.59483 / 0.70083 |
| 02/197179480 | [[-12397, -2514.8], [-1511, 10604]] | [[-13467, -2592.1], [-1900.8, 11927]] | 0.73972 / 0.719 | 0.85139 / 0.8814 |
| 02/225662743 | [[-10645, -1713.9], [-1733.1, 11396]] | [[-11921, -1928.3], [-2100.7, 12300]] | 0.67676 / 0.82453 | 0.83334 / 0.94771 |
| 02/256401563 | [[-10122, -714.04], [-1652, 6745.6]] | [[-12313, -877.48], [-1968.2, 8033.2]] | 0.43303 / 0.36088 | 0.6268 / 0.50151 |
| 02/285100385 | [[-8979, -719.88], [-636.08, 3999.3]] | [[-10433, -1142.5], [-947.23, 5321.4]] | 0.50338 / 0.29958 | 0.65586 / 0.48501 |
| 02/315799046 | [[-10287, -1277.2], [-1776.9, 9752.7]] | [[-11487, -1631.5], [-2500.6, 11073]] | 0.59844 / 0.58684 | 0.72622 / 0.74472 |
| 02/342069007 | [[-9399.7, -1162], [-1370.1, 8615.5]] | [[-10802, -1409.7], [-2617, 10722]] | 0.49457 / 0.28208 | 0.64165 / 0.45293 |
| 02/366271510 | [[-8154.9, -1316.2], [-2226.5, 9937.4]] | [[-9010.3, -1385.2], [-3202.2, 12155]] | 0.57622 / 0.35507 | 0.675 / 0.52568 |
| 02/408515150 | [[-9491.2, -903.75], [-1435, 8013.4]] | [[-11194, -703.53], [-1411.3, 8992.3]] | 0.62643 / 0.56869 | 0.82488 / 0.68187 |
| 02/437405266 | [[-8171, -668.43], [-1286.3, 6948.9]] | [[-9053.3, -575.95], [-1539.8, 7301.3]] | 0.57187 / 0.62481 | 0.69202 / 0.64892 |

| Lag ms | Held session | Median held R² X/Y | Median RMS X/Y |
| --- | --- | --- | --- |
| 0 | 01_normal_validated_bias_101933.txt | 0.61212 / 0.60367 | 95.268 / 96.755 |
| 0 | 02_normal_validated_bias_111845.txt | 0.56296 / 0.56387 | 95.752 / 94.049 |
| 60 | 01_normal_validated_bias_101933.txt | 0.76651 / 0.77982 | 77.461 / 71.634 |
| 60 | 02_normal_validated_bias_111845.txt | 0.67121 / 0.57702 | 84.875 / 85.095 |

Transfer diagnostics refit balanced full matrices without the held session at zero and selected lag. Lag selection itself used both training sessions: this is NOT nested unbiased latency CV. The fixed final holdout was not scanned. Timestamp-based interpolation uses interval-average rates at interval centers on common support for all 17 lags, excludes >120 ms gaps and does not reconstruct the missing high-rate gyro waveform. A +60 ms optimum is evidence of temporal mismatch, not proof of optical exposure latency; correlated hand translation can also shift this objective. No timing correction is installed and no lag-adjusted final matrix is recommended.

## Outliers and stationary baselines

| Session/capture | Magnitude median/p95/p99/max | Residual outliers X/Y | Valid n |
| --- | --- | --- | --- |
| 01/interval_217856688 | 174.67 / 411.34 / 575.57 / 1172.8 | 1/9 | 246 |
| 01/interval_245409163 | 150.59 / 353.67 / 751.01 / 939.94 | 5/16 | 246 |
| 01/interval_285231635 | 125.6 / 371.85 / 410.18 / 1020.9 | 2/11 | 250 |
| 01/interval_312302932 | 177.11 / 399.57 / 418.97 / 508.45 | 3/1 | 244 |
| 01/interval_344606790 | 210.3 / 404.96 / 564.05 / 640.32 | 5/9 | 240 |
| 01/interval_371195416 | 146.16 / 320.33 / 421.7 / 594.63 | 4/3 | 242 |
| 01/interval_397267233 | 162.77 / 321.03 / 609.36 / 839.39 | 5/0 | 248 |
| 01/interval_424974174 | 223.76 / 393 / 799.22 / 962.2 | 8/4 | 244 |
| 02/197179480 | 154.18 / 367.02 / 597.77 / 730.36 | 4/11 | 246 |
| 02/225662743 | 166.13 / 325.84 / 352.87 / 840.77 | 2/2 | 250 |
| 02/256401563 | 199.31 / 403.3 / 859.36 / 1096.6 | 7/13 | 250 |
| 02/285100385 | 172 / 381.59 / 708.87 / 1087.6 | 4/25 | 245 |
| 02/315799046 | 190.48 / 360.71 / 722.23 / 821.1 | 7/3 | 237 |
| 02/342069007 | 201.95 / 580.35 / 1020.1 / 1148.6 | 4/18 | 235 |
| 02/366271510 | 153.13 / 403.03 / 1115.4 / 1167.5 | 4/16 | 222 |
| 02/408515150 | 155.21 / 357.98 / 402.58 / 913.92 | 3/10 | 248 |
| 02/437405266 | 116.56 / 359.72 / 391.16 / 648.11 | 7/2 | 246 |
| 04/177840286 | 127.43 / 296.36 / 308.92 / 316.25 | 0/0 | 74 |
| 04/205890253 | 88.813 / 301.3 / 318.74 / 321.3 | 0/2 | 74 |
| 04/236467642 | 155.12 / 358.76 / 367.42 / 367.64 | 0/1 | 74 |
| 04/261316512 | 135.71 / 377.19 / 404.26 / 412.23 | 1/0 | 74 |
| 04/286564052 | 61.804 / 374.93 / 412.2 / 432.21 | 3/3 | 74 |
| 04/311045188 | 186.43 / 393.64 / 463.85 / 520.79 | 0/0 | 68 |
| 04/338947780 | 12.655 / 355.49 / 395.38 / 406.25 | 7/9 | 74 |
| 04/363510123 | 194.56 / 401.85 / 406.52 / 406.79 | 0/0 | 70 |
| 05/118503773 | 305.83 / 415.25 / 550.08 / 556.57 | 0/0 | 60 |
| 05/146658731 | 301.49 / 558.21 / 981.89 / 1057.3 | 5/0 | 68 |
| 05/180362868 | 308.35 / 557.47 / 875.36 / 956.12 | 0/1 | 62 |
| 05/202679436 | 309.93 / 722.99 / 935.03 / 936.69 | 1/0 | 73 |
| 06/289854137 | 182.47 / 370.34 / 723.31 / 1116.3 | 1/0 | 68 |
| 06/320205227 | 206.24 / 393.77 / 1120.8 / 1126.3 | 2/2 | 65 |
| 06/345905499 | 261.64 / 358.69 / 380.05 / 386.36 | 0/0 | 74 |
| 06/374080163 | 208.6 / 370.47 / 380.16 / 386.77 | 0/0 | 72 |
| 06/399769409 | 156.06 / 362.82 / 380.63 / 404.91 | 0/0 | 74 |

Magnitude=hypot(corrected X,Y), counts/frame. Residual outlier: |residual−median|>max(1,6×1.4826×MAD), per capture/channel using the fixed candidate. Counts are diagnostics, not discarded training rows. Large optical values during genuine rotation are not necessarily faults.

| Session | Residual outliers X/Y | Rows |
| --- | --- | --- |
| 01 | 33 / 53 | 1960 |
| 02 | 42 / 100 | 2179 |
| 04 | 11 / 15 | 582 |
| 05 | 6 / 1 | 263 |
| 06 | 3 / 2 | 353 |

Baseline/excluded low-excitation 05/224943745:

| Field | Mean | SD | Median | p95 | Max |
| --- | --- | --- | --- | --- | --- |
| raw_x | -1.825 | 24.26 | -1 | 36.1 | 59 |
| raw_y | 4.685 | 35.156 | 5.5 | 61.1 | 97 |
| corrected_x | -5.135 | 24.26 | -4.31 | 32.79 | 55.69 |
| corrected_y | 2.995 | 35.156 | 3.81 | 59.41 | 95.31 |

Baseline/excluded low-excitation 06/190842408:

| Field | Mean | SD | Median | p95 | Max |
| --- | --- | --- | --- | --- | --- |
| raw_x | 0.81143 | 2.0196 | 0 | 4 | 11 |
| raw_y | 1.36 | 2.8247 | 1 | 6 | 12 |
| corrected_x | 0.49143 | 2.0196 | -0.32 | 3.68 | 10.68 |
| corrected_y | 0.54 | 2.8247 | 0.18 | 5.18 | 11.18 |

Only 06/190842408 is the explicitly labelled stationary 14-second hardware test. The low-excitation 05 capture is excluded but is not assumed physically stationary. Baseline tables use all stored raw rows, not only fit windows.

## HISTORICAL HOLDOUT — session 03

| Capture | R² X | R² Y | RMS X | RMS Y | Roll-dominant R² X/Y | Pitch-dominant R² X/Y | Both ≥0.8 |
| --- | --- | --- | --- | --- | --- | --- | --- |
| 113950775 | 0.42265 | 0.59836 | 144.38 | 119.27 | 0.40306 / -0.26617 | 0.56181 / 0.677 | False |
| 144642011 | 0.54242 | 0.59717 | 125.08 | 138.71 | 0.53534 / -0.45821 | 0.52172 / 0.60457 | False |
| 174914611 | 0.48443 | 0.48781 | 122.91 | 127.9 | 0.67273 / -0.16498 | 0.50908 / 0.66471 | False |
| 209240766 | 0.79675 | 0.51999 | 69.549 | 146.55 | 0.89896 / 0.065441 | 0.51287 / 0.53052 | False |
| 237591941 | 0.69304 | 0.76419 | 64.132 | 72.7 | 0.84344 / 0.2041 | -0.20201 / 0.79784 | False |

**FAIL against both-channel whole-capture R²≥0.8.** Two Roll-dominant X subsets exceed 0.8; the strongest Pitch-dominant Y subset is approximately 0.79784. This supports the dominant coupling but does not validate a final cross-session matrix. It does not prove that the matrix alone causes residuals.

## Engineering conclusion and verification

HISTORICAL_MATRIX_PROVISIONAL, rather than rejecting the dataset merely because individual whole fits failed. Roll→X is negative across five sessions; Pitch→Y is positive across two. Roll session means span about −10577 to −7349, which is material variation. k_x_pitch and k_y_roll signs are unstable and intervals include zero; the independent-column approximation cannot separate small cross coupling from secondary excitation and unmeasured translation. OLS/Huber changes are material, and the +60 ms diagnostic indicates unresolved temporal association. Therefore this is a useful historical estimate, not a physically verified final compensation matrix. No four set commands or new generic capture campaign is prescribed.

No firmware/native build is required under the requested scope: only offline Python and documentation were added. Verification: new batch analyzer 11/11 tests PASS; existing rotation analyzer 12/12 PASS; existing axis analyzer 6/6 PASS. git diff --check passes with pre-existing line-ending warnings. The JSON includes every fold, full per-capture latency sweep, rejection count, bias record and build identity for independent review.

Reproduce:

```text
python tools/analyze_flow_rotation_batch.py <dataset-directory> --output docs/analysis/flow-historical-results.json
python tools/report_flow_rotation_batch.py <dataset-directory> docs/analysis/flow-historical-results.json docs/analysis/FLOW-HISTORICAL-REPORT.md
python tools/test_analyze_flow_rotation_batch.py
```
