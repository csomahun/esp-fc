# Automatic startup ground calibration

No `height_calibrate_ground` command is needed for normal startup. The estimator already collected a baseline automatically when none existed; this change makes that lifecycle visible, explicitly discards unfinished acquisition on ARM, and adds conservative disarmed ground-reference drift tracking.

## Startup and quality checks

With the aircraft stationary and disarmed, the normal IMU/barometer scheduler feeds the same `GroundPressureWindow` used by manual calibration. There are no waits, delays, extra sensor reads or EEPROM writes.

- Valid, fresh IMU with a valid attitude quaternion is required. Each gyro axis must be below 0.15 rad/s; acceleration magnitude must be within 0.35 m/s² of gravity.
- Pressure must be finite, 30,000–120,000 Pa, and no older than 150 ms. Missing pressure intervals longer than 150 ms interrupt acquisition.
- At least four complete seconds, 100 samples, and eight half-second bins with at least eight inliers each are required. At approximately 30 Hz this normally completes in about 4–5 seconds.
- Existing robust pressure checks are unchanged: 20% trimmed candidate mean, inlier standard deviation at most 15 Pa, at most 5% isolated outliers, and at most 6 Pa difference between the two complete two-second means. Outlier classification uses the existing 15 Pa floor / six robust standard deviations.
- Rejected stable-window candidates advance every half second. Motion/invalid inputs discard the usable interval. An unsuccessful attempt restarts after 20 seconds. Reasons and counters remain available in `height_calibration_status`.

Acceptance explicitly initializes relative height to zero. Physical camera height is relative height plus the configured `height_camera_ground_offset_m`; with an offset of 0.05 m it starts at approximately 0.05 m. No defaults or saved settings change.

## Disarmed tracking and flight freeze

Acceptance now explicitly resets the observer, pressure/filter histories, FLOW filter history, innovation/noise history, outlier candidate and prediction bookkeeping. It establishes `groundConfirmed` from the accepted stationary calibration and enters tracking immediately, without testing the old estimated height.

After acceptance, a five-second PT1 updates the pressure reference toward the pressure represented by the previous accepted median altitude. A double-precision accumulator avoids losing slow sub-Pa changes to float rounding. Existing estimator and FLOW filters follow the gradual reference adjustment; tracking does not snap fused height to zero or reset velocity.

Tracking requires all of:

- DISARMED, confirmed ground evidence, and at least 500 ms stationary confirmation;
- valid IMU younger than 50 ms and previous accepted pressure younger than 150 ms;
- a new pressure interval greater than zero and no longer than 150 ms;
- finite instantaneous relative pressure height and accepted median altitude.

Tracking eligibility no longer requires near-zero height or an airborne-height/noise threshold. Barometric drift alone cannot revoke the accepted ground state. IMU-detected movement revokes ground evidence, preventing a later elevated stationary bench hold from being silently zeroed. Manual calibration or post-flight disarm reacquisition establishes ground again. Stationarity cannot distinguish an undetected perfectly constant-velocity displacement from atmospheric drift; the policy follows the accepted stationary-ground assumption.

A negative barometric excursion may temporarily make the measured relative height negative while the five-second tracker converges. This fix does not clamp height, fabricate a positive camera height, or adapt the reference in flight. A continuing pressure disturbance after arming can still invalidate FLOW's physical-height check; the new regression verifies removal of the stale-state/circular-tracking failure, not immunity to arbitrary in-flight sensor disturbances.

ARM immediately stops tracking and freezes the reference regardless of apparent stationarity. If startup calibration was incomplete, ARM discards the partial window and cannot accept a baseline in flight. DISARM after flight clears the old baseline and runs the complete stationary quality checks again before accepting a new ground origin. Recovery never changes arming state.

`height_calibrate_ground` remains available while disarmed, clears the baseline and restarts the same acquisition. Its armed check now also checks the estimator's own armed context. The startup-done diagnostic records whether calibration has succeeded during this boot; after manual/post-flight reset, baseline validity and calibration state indicate that reacquisition is pending.

## Diagnostics

Both `height_calibration_status` and `height_debug` now include:

```text
startup_ground_calibration_state
startup_ground_calibration_done
ground_reference_tracking_active
ground_reference_frozen
ground_pressure_reference
relative_height
camera_height
```

State reports the acquisition/rejection reason before acceptance; thereafter TRACKING, ACCEPTED, WAIT_GROUND_REACQUISITION or FROZEN. `ground_reference_frozen=1` means armed; check baseline validity separately. Pressure is Pa, heights are metres. FLOW's separately filtered camera height remains in the existing height diagnostics.

FLOW activation is unchanged: AIRMODE OFF retains normal airborne thresholds/dwell; AIRMODE ON bypasses them and can use a valid positive 0.05 m physical camera height. Gains, scale, mapping, FLOW zero calibration, PID, mixer, motor mapping, I2C safety and AIRMODE mixer behavior are untouched.

## Regression and bench checks

New tests cover automatic boot acquisition, motion/noise rejection and retry, two metres of equivalent atmospheric drift over 350 seconds while stationary, camera offset, ARM freeze under changing pressure, DISARM reacquisition, manual recalibration, and interruption of partial acquisition by ARM. Existing elevated-hold tests still verify that loss of ground evidence does not silently zero an elevated plateau.

Native replay checkpoint schema is now 2 and includes the tracking accumulator/flags. The reader accepts schema 1 and initializes those new fields from the recorded baseline. Acquisition-window internals remain outside the checkpoint because native capture requires a valid baseline and aborts on baseline loss/arming. No EEPROM schema changes.

With propellers removed, boot stationary and inspect `height_calibration_status` after about five seconds. Verify baseline valid, startup done, relative height near zero and camera height near the configured offset. Observe tracking while stationary. ARM should show frozen=1 and tracking=0; the exact pressure reference must remain fixed until DISARM. After DISARM, wait for the full calibration window again. Hardware noise may lengthen acquisition; inspect rejection reasons instead of accepting an unstable baseline.

Changed files: `lib/Espfc/src/HeightEstimator.h`, `lib/Espfc/src/HeightReplayCodec.h`, `lib/Espfc/src/Cli.h`, `test/test_height_estimator/test_height_estimator.cpp`, and this document. No firmware flashing.

Validation: `pio test -c test/all_native.ini -e native`: **348/348 passed**, 15 suites. `pio run -e esp32s3`: **passed**; RAM 238,280 bytes (72.7%), flash 1,046,977 bytes (16.0%). Logs: `.pio/ground-all-tests.log`, `.pio/ground-build.log`. The stationary drift regression checks relative height within 0.06 m of zero and physical camera height within 0.06 m of the 0.05 m offset throughout the final settled state. Real-hardware pressure noise and startup settling still require bench verification.


## Acceptance-transition regression

The added regression seeds -0.20 m fused/barometer/FLOW history and contaminated velocity/noise/innovation before acceptance. On the acceptance sample it asserts zeroed observer/filter state, startup done, ground confirmed, tracking active, and valid 0.05 m camera height. It then applies a negative stationary pressure excursion, allows tracking to settle, and runs the real FLOW velocity builder plus VELOCITY_PI for 14 seconds after ARM. Every post-priming sample must retain valid positive camera height and active roll/pitch PI, while the pressure reference remains exactly frozen. Existing elevated-hold regressions now include actual IMU motion to distinguish displacement from stationary pressure drift.

This follow-up changes only `HeightEstimator.h`, height-estimator regression tests and this document. No FLOW activation/controller changes or replay layout changes are needed.

Follow-up validation: **349/349 native tests passed** across 15 suites; **ESP32-S3 build passed**. RAM 238,280 bytes (72.7%), flash 1,046,901 bytes (16.0%). Logs: `.pio/ground-transition-all-tests.log` and `.pio/ground-transition-build.log`. Firmware was not flashed.
