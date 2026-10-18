# FLOW ToF height continuity (2026-10-17)

## Findings and scope

The existing TofFilter already retains its accepted filtered height on raw range,
status, timeout and bus rejections. A raw_below_min sample of 23-30 mm does not
replace a previous 0.6 m filtered height. The same retained state already reaches
selectHoverHeight, MotionEstimator::onFlow/tick and the VELOCITY_PI airborne gate.
There is no separate new cache and no fabricated measurement timestamp.

Consequently an immediate height_invalid after an isolated raw rejection with a
fresh, previously eligible height cannot be attributed to the basic raw rejection
branch from this source alone. A flight recording/configuration is needed to
attribute that specific reported event. Independent estimator min/max, source,
IMU/tilt and accepted age can still deny control while graceUses increments.

The audit found actual gaps: retained samples had no accepted source-policy
identity or acquisition-configuration invalidation; raw status/range checks could
mask simultaneous hard IMU/tilt failure; selected-height diagnostics reported a
120 ms deadline although the estimator used its general 250 ms deadline and the
ToF selector used 150 ms. Cached source-4 samples supplied directly to the
estimator were not independently constrained to the ToF deadline.

## Changes

* Keep the existing filtered/velocity values, filter priming and lastValidUs in
  TofFilter::state. Rejecting raw=25/status=11 or raw=8190/status-invalid only
  updates raw diagnostics and rejection counters. It never enters either filter.
* The original accepted timestamp has a strict age < TofState::FRESH_US (150000 us)
  deadline. At exactly 150000 us ToF is unavailable. New accepted samples replace
  the retained value immediately with the existing filter output; recovery filter
  dt is measured from the previous accepted sample. No extra smoothing is added.
* MotionEstimator now independently enforces that same source-4 deadline in both
  onFlow and tick, including validHeight and height rejection diagnostics. Other
  height sources keep their existing 250 ms policy. Velocity freshness and all
  independent gates remain unchanged.
* TofFilter observes source policy, sensor enable, ToF range/tilt and filter
  configuration each device update and sample. A change disqualifies continuity;
  a new accepted sample is required. The accepted policy is also checked by the
  selector, so a snapshot from another policy cannot be selected before the
  acquisition owner processes the change. Nonfinite/nonpositive or newly
  out-of-ToF-range filtered heights cannot be selected. Estimator bounds are
  checked separately and cannot be bypassed by retention.
* Invalid configuration, disabled/uninitialized sensor, invalid/nonfinite attitude
  and excessive tilt cannot start grace. IMU/tilt checks precede soft raw failures,
  so a bad raw measurement cannot hide a simultaneous hard dependency failure.
  A hard failure cannot be revived by a subsequent soft rejection.
* No prior accepted sample means no height and no controller activation. A later
  first accepted sample initializes normal priming/dwell; there is no startup latch.

Runtime path: TofDevice::update -> TofFilter -> hoverInput -> selectHoverHeight ->
MotionEstimator::onFlow/tick -> cached controlVelocity -> FlowHold/FlowVelocityPi
-> existing ANGLE offsets. The selected accepted timestamp and source do not
change during a soft rejection, so no height-only reprime, airborne dwell reset
or live PI reset occurs within grace. New FLOW frames may legitimately update PI;
retention does not freeze or duplicate PI integration.

No gains, scale, K matrix, axis mapping, gyro production/history/integration,
height bounds, activation heights, PID/mixer settings or stored layouts changed.
Existing user edits allowing 5-degree FLOW velocity limits and a 300 ms sample
setting were preserved. Two old validation fixtures and one synthetic controller
stale test were updated to those existing user bounds, not used to change tuning.
The estimator's separate accepted-velocity 120 ms expiry remains unchanged.

## Files changed

Runtime: lib/Espfc/src/Control/Hover.h, Control/HoverHeight.h,
Control/FlowVelocity.h, Control/TofHeightDiagnostics.h, Device/TofDevice.h and
MotionEstimator.h. All paths in this paragraph are under lib/Espfc/src.

Tests: test/test_flow_velocity/tof_continuity_tests.h (new),
test_flow_velocity.cpp, robustness_tests.h and active_height_diag_tests.h in the
same group; test/test_flow_hold/hover_tests.h, test_flow_hold.cpp and
tof_height_diag_tests.h in that group. This document records the change.

## Diagnostics

Existing tof_grace_uses increments per successfully bridged rejected measurement
(or rejected device update); tof_grace_expirations increments once when a retained
episode reaches its deadline. last_valid_tof_age_us uses the accepted timestamp,
never the latest rejected raw timestamp. Raw distance, status, flags, rejection,
invalid count and bus failures remain visible.

The existing tof_height_diag_status now also prints estimator_height_data as
LIVE_TOF, RETAINED_TOF, OTHER_SOURCE or INVALID, based on bounded selected-height
eligibility. controller_height_data keeps its existing names. Selected rejection
and timeout descriptions now match actual source-specific estimator eligibility.
The historical diagnostic selected_age_ge_120ms observation bit remains an age
observation; it is not an independent height gate. No new Blackbox mode was added.

## Verification

Six additional integrated tests exercise bad startup then normal activation;
0.6 m -> two 25 mm/raw_below_min rejections spanning 80 ms -> immediate filtered
0.52 m recovery; continued active PI with unchanged roll/pitch reset counts and
one activation; availability at 149999 us and expiry at 150000 us while fresh FLOW
continues; source/configuration changes; simultaneous raw and hard IMU/tilt errors;
micros wrap; and estimator height bounds. Existing status-invalid retention,
gyro, IMU 50 ms, DIRECT, calibration, storage and PI regressions remain included.

Commands:

```
pio test -c test/all_native.ini -e native
pio run -e esp32s3
```

ESP32-S3 release build: SUCCESS; static RAM 257368 / 327680 bytes;
flash 1136729 / 6553600 bytes. Cli::execute stack frame check: 912 / 1536 bytes.
No new runtime allocations or stored configuration format changes.
Final full native suite: **474/474 PASS, 15 groups**. git diff --check: PASS. Logs: .pio/tof-continuity-native.log and
.pio/tof-continuity-build.log. No hardware upload or settings save is performed.

## Manual hardware check

After separate reviewed installation, preserve settings and wait for calibration.
Record disarmed baselines using tof_height_diag_status, flow_gyro_coverage_status
and flow_active_gate_status. Repeat the established short flight with the existing
Blackbox mode, then land/disarm and collect the same commands before reboot.
For raw_below_min/status-invalid episodes, verify rejected raw values remain
visible while selected height stays at the last accepted filtered value, accepted
age increases, and PI/dwell reset counters do not increase solely for height.
On recovery verify accepted age restarts only for a valid sample and the new
existing-filter output is used immediately. Missing valid ToF for 150 ms must
still invalidate required ToF. AUTO retains its existing barometer fallback policy.
Check source/configuration changes and independent gates separately. Native tests
and compilation do not establish hardware flight performance.
