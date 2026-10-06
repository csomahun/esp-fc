# FLOW guard and recovery fixes

This change fixes confirmed software issues. It does not establish that this
aircraft can hover reliably; attitude tracking and physical thrust response still
require hardware validation. No tuning values were applied or firmware flashed.

## Changes

- One shared attitude/yaw check serves incoming FLOW frames and the continuous
  validity check. It also rejects nonfinite attitude/yaw values.
- New append-only rejection codes:18 YAW_RATE_EXCEEDED,19 TILT_EXCEEDED. Code15
  remains reserved for old ATTITUDE_OR_YAW logs. Existing codes are not renumbered.
- Continuous invalidation now updates the numeric reason, rather than leaving
  ACCEPTED in FLOW_TIMING while the velocity-valid bit becomes false.
- Transient yaw/tilt rejection retains velocity-filter priming: the next complete
  good FLOW interval can be accepted immediately. It does not resurrect invalid
  measurements. Existing accepted-velocity cache timeout remains unchanged.
  Hard height/IMU/nonfinite faults still reset the filter.
- `flow_vel_yaw_max_dps` controls both checks, in degrees/second. Default28.64789
  is the previous0.5rad/s limit. Valid range1..360, finite only; zero does not
  disable the guard. No higher flight limit is selected automatically.
- Schema7 appends one4-byte float to ModelConfig. Exact same-target schemas1..6
  retain their stored prefix; missing guard setting gets the original limit.
  Invalid values fall back to that limit. Existing settings are not retuned.

## Diagnostics

```text
flow_control_status
flow_timing_status
get flow_vel_yaw_max_dps
```

`flow_control_status` reports actual ANGLE activation, AIRMODE selection,
ANGLE_REQUIRED when necessary, pitch inactivity reason, configured levelP,
effective outer-loop Kp, and the nominal rate request for a10deg error.
This exposes the logged levelP5 -> gain0.5/s relationship without silently
changing an aircraft's saved attitude tuning or mode assignments.

`flow_timing_status` adds current rejection, live yaw rate, guard setting and
current attitude-guard reason. Last-rejected-frame data and per-frame counters
remain separate: continuous guard invalidation does not count another FLOW frame.

FLOW_TIMING debug mapping is unchanged; debug[4] now distinguishes18 yaw and19
tilt. Debug[3] remains gyro age, not yaw rate. Use standard gyroADC[2] for yaw rate.

The setting uses normal CLI and save semantics:

```text
set flow_vel_yaw_max_dps = 28.64789
save
```

This restores the original limit; it is not an instruction to raise it for flight.
The roll/pitch guard stays20deg. Rotation compensation still models roll/pitch,
not yaw. A larger guard permits operation in an unvalidated optical regime until
bench measurements establish otherwise.

## Verification after the user installs firmware

1. With props removed, inspect `build_info`, `flow_control_status` and saved guard.
2. Select ANGLE; verify ANGLE_OK. AIRMODE alone must show ANGLE_REQUIRED. No mode
   is silently enabled and no receiver channel assignments are changed.
3. Complete stationary zero/height calibration. Rotate about yaw and inspect
   FLOW_TIMING or `flow_timing_status`: excessive yaw reports18, excessive tilt19.
   Return to the valid region and confirm recovery on the next good FLOW interval.
4. Record controlled yaw rotation with `flow_rot_capture` and standard gyro logging
   before deciding whether raising the limit admits false translation.
5. Independently establish reliable ANGLE attitude tracking. Read `get pid_level_`;
   the previously logged levelP5 yields a slow nominal angle response. Do not
   assume changing FLOW gains repairs failure to track desired attitude.

No changes to I2C clock/safety, PID gains, motor mapping, mixer, FLOW scale/signs,
height estimator or AIRMODE mixer/activation semantics are included.
The user's existing expanded FLOW gain/angle limits and5deg defaults are retained.

## Files and tests

Runtime: Control/FlowVelocity.h, Control/FlowHold.h, MotionEstimator.h,
SerialManager.cpp, Cli.h. Persistence: ModelConfig.h, Model.h, Storage.h.
Tests: test_flow_velocity (frame/tick guard, next-good recovery, threshold bounds,
NaN, save/load and v6 migration), test_flow_hold and test_height_estimator (schema
assertions). The preview clamp test explicitly sets1deg instead of depending on
the old default. Existing cache, mode-gate and fault tests remain in the full suite.

Final logs: `.pio/flow-guard-final-tests.log`, `.pio/flow-guard-final-build.log`.
