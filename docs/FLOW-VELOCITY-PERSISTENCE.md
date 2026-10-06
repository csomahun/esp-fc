# FLOW velocity sample persistence

The PI already retained its output for an unchanged sequence. However, MotionEstimator publishes rejected frames with invalid velocity/timing flags, and FlowHold previously used those flags to reset PI immediately. Thus intermittent timing/rotation rejection could create correction pulses even though a recent accepted velocity remained usable. This is a confirmed code path; it does not establish why hardware rotation timing rejects so many frames.

FlowHold now owns a separate last-accepted velocity sample. Only a valid sample with matching configuration revision, usable height, finite velocities and valid required timing/rotation can update it. The original sample timestamp is retained. A bad frame cannot refresh the cache or compute a new PI update.

For armed control, the cache is usable through `flow_hold_sample_timeout_ms` inclusive (normally 120 ms). PI updates only on a new accepted sequence. Between samples, including rejected timing/rotation frames, the previous correction remains applied without repeated integral updates. After expiry the normal PI reset clears output. A new accepted sample resumes updates.

The hold does not bypass source/IMU freshness, raw FLOW validity/freshness, zero calibration, usable physical scaling height, receiver/failsafe, enable, arming, ANGLE, AIRMODE/airborne gates or axis stick override. Configuration changes invalidate the cache. DIRECT mode clears it. Disarmed preview continues to use the incoming frame rather than a held control measurement. Height fallback, estimator fusion, mapping/scales, gains/limits, mixer and I2C safety are unchanged.

`flow_velocity_debug` / `flow_velocity_status` retain the incoming frame diagnostics and additionally report:

- `new_velocity_sample_valid`: a newly observed sequence passed acceptance on this controller update;
- `cached_velocity_valid`: an accepted cache exists and is within the timeout;
- `cached_velocity_age_ms`: age of its original timestamp; UINT32_MAX if never acquired;
- `velocity_valid_for_control`: fresh cache plus common flight gates;
- `correction_held_from_last_valid_sample`: an axis is active without a new accepted frame on this update;
- `cached_velocity_lateral`, `cached_velocity_longitudinal`: held values in m/s.

Individual axes can still be inactive due to stick override, zero gain or priming even when common gates pass. Diagnostics describe the published controller snapshot, so the new-sample event may not be visible on a slow CLI poll.

## Blackbox mapping change

For **FLOW_PITCH and FLOW_LATERAL only**, debug[3] now reports the cached velocity while valid for control. Debug[0..2], [4..6] retain their previous meanings. Decode debug[7] as an unsigned 16-bit mask:

| Bits | Meaning |
|---|---|
| 0..7 | Existing incoming FLOW/calibration/velocity/rotation/height, axis-active, saturation and stick-override flags |
| 8 | New accepted velocity sample |
| 9 | Cached velocity fresh |
| 10 | Velocity valid for control |
| 11 | Correction held |
| 12..15 | Cached sample age in 10 ms units, saturated at 150 ms |

The former high-byte raw FLOW age encoding is replaced in these two modes. Other FLOW debug modes retain their existing encoding. Incoming velocity/rotation bits can be clear while cache/control/held bits and axis-active remain set: that now explicitly represents bounded retention after a rejected frame.

The regression runs 800 Hz control with 25 Hz FLOW, configured rotation compensation, +0.18 m/s longitudinal velocity, Kp=5 and a one-degree limit. It checks continuous -0.90-degree output, held output during bad rotation/timing frames, exact timeout expiry, recovery to -0.80 degrees at +0.16 m/s, and immediate RX gate shutdown. Blackbox cached velocity/output/flags are also asserted.

Changed files: `lib/Espfc/src/Control/FlowHold.h`, `lib/Espfc/src/Blackbox/FlowLog.h`, `lib/Espfc/src/Cli.h`, `test/test_flow_velocity/test_flow_velocity.cpp`, and this document. No EEPROM changes or firmware flashing.

Validation: **352/352 tests passed** across all 15 native suites; **ESP32-S3 build passed**. RAM 242,752 bytes (74.1%); flash 1,049,177 bytes (16.0%). Logs: `.pio/persistence-tests.log`, `.pio/persistence-build.log`. DIRECT mode retains its original exclusive timeout boundary; VELOCITY_PI uses the requested inclusive boundary. Existing configuration-change priming behavior is preserved.
