# FLOW velocity-hold activation with AIRMODE

AIRMODE OFF retains the existing relative-height hysteresis and activation dwell. AIRMODE ON bypasses that gate and the FLOW low-throttle activation veto. It does not bypass arming, ANGLE selection, receiver/failsafe, calibration, sample/gyro freshness, timing, rotational-compensation validity when enabled, or usable scaling-height checks.

FLOW uses the AIRMODE AUX switch selection (`isSwitchActive(MODE_AIRMODE)`), not the mixer mode bit: the existing mixer bit is delayed until throttle exceeds 1400. The mixer latch and AIRMODE motor behavior are unchanged. Here `airmode_active` means the AIRMODE selection used by FLOW.

The velocity sample builder and its live validity check accept a positive finite camera height below `flow_min_height` only with AIRMODE selected. Existing height-source freshness and maximum-height checks remain. Thus relative height 0 m plus camera offset 0.05 m can provide scaling at takeoff. No scaling constants, height estimator equations or PI gains change.

The normal airborne gate continues updating independently for diagnostics and normal behavior on switching AIRMODE OFF. There is no airborne-height or dwell requirement in the AIRMODE activation decision. Existing new-sample/filter priming and configuration-change handling still apply; activation is permitted immediately, with outputs evaluated on accepted FLOW samples.

Legacy DIRECT mode, which has no airborne gate or metric-height scaling, retains its activation behavior. This change concerns the VELOCITY_PI airborne activation path.

`flow_hold_debug` and the existing FLOW HOLD stream now include:

- `airmode_active`: AIRMODE switch selected for FLOW.
- `normal_airborne_gate`: unmodified normal gate result.
- `airborne_gate_bypassed`: AIRMODE bypass selected for VELOCITY_PI.
- `flow_activation_allowed`: shared activation checks passed; individual axes can still be inactive due to stick override, priming or zero gain.
- `camera_height_used`: physical height in the velocity sample, metres; inspect validity before interpreting an invalid sample.
- `flow_roll_active`, `flow_pitch_active`: actual per-axis controller activity.

Regression coverage includes OFF below/above threshold and dwell, ON at zero relative height, remaining active below threshold, both switch directions while armed, invalid/stale FLOW, nonpositive/nonfinite/invalid height, calibration/gyro/RX/disarmed rejection, and live 0.05 m camera-height scaling. An older height test's valid velocity fixture now supplies its configured 0.20 m camera height instead of leaving it zero.

Files changed: `Control/FlowHold.h`, `Controller.cpp`, `MotionEstimator.h`, `SerialManager.cpp`, `Cli.h` under `lib/Espfc/src`; `test/test_flow_velocity/test_flow_velocity.cpp`; `test/test_height_estimator/test_height_estimator.cpp`; this document. No configuration layout/default changes. No flashing.

Validation: `pio test -c test/all_native.ini -e native`: 346/346 passed across 15 suites. `pio run -e esp32s3`: passed; RAM 238,280 bytes (72.7%), flash 1,045,877 bytes (16.0%). Logs: `.pio/airmode-tests.log` and `.pio/airmode-build.log`.
