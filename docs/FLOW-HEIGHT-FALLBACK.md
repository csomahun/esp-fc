# FLOW velocity height fallback

`flow_height_fallback_m` defaults to **0.30 m**, with a finite allowed range **0.05–1.00 m**. It is saved by the normal `save` command. EEPROM v5 appends four bytes; exact v1–v4 layouts migrate without altering existing tuning, using 0.30 m for the new setting. Runtime last-valid history is not persisted.

FLOW's velocity-height selector uses this priority:

1. Positive explicit `flow_height_override_m`.
2. Current fresh, positive, finite estimator camera height within the existing maximum bound.
3. While armed in VELOCITY_PI: last usable estimator camera height, no older than 500 ms, floored to `flow_height_fallback_m`.
4. While armed in VELOCITY_PI: fixed `flow_height_fallback_m`.

The fallback floor never applies to a current usable estimator height or explicit override. With AIRMODE selected, current 0.08 m stays 0.08 m. Invalid estimator plus recent 0.05/0.18 m uses 0.30 m; recent 0.42 m stays 0.42 m; after 500 ms it becomes 0.30 m. Cache age uses the source timestamp, not repeated reads or fallback output. DISARM clears the previous-flight cache. Normal acquisition/filter priming still applies when there are not yet accepted FLOW samples.

Only the control-velocity height path receives fallback. The height observer and its validity are unchanged. Flow sample validity/freshness, calibration, timing, gyro/rotation checks, RX/failsafe, enable, disarm, output limits and axis override still apply. Existing FLOW height bounds also remain. AIRMODE activation behavior is unchanged: ON bypasses the airborne gate; OFF still requires the normal airborne gate, which can independently inhibit control when observer height is invalid.

Use `flow_velocity_debug` or `flow_velocity_status` for:

```text
estimator_height_valid
flow_height_valid
flow_height_source
flow_height_used_m
last_valid_height_m
last_valid_height_age_ms
flow_height_fallback_m
fallback_active
```

Sources: ESTIMATOR, OVERRIDE, LAST_VALID, LAST_VALID_FLOORED, FALLBACK, INVALID. A never-acquired last-valid age is UINT32_MAX. The legacy `height_source` output and `flow_height_debug` source also report fallback correctly. Per-axis activity remains in `flow_hold_debug`.

Example configuration (not applied by this change):

```text
set flow_height_fallback_m 0.30
save
```

The regression tests cover all requested source/floor examples, expiry, absent history, override priority, continuing velocity/PI under invalid height, stale FLOW rejection, disarm, range validation, storage round-trip and v4 migration. Source selection changes do not rescale gains, rotate axes or change the height estimator. No firmware is flashed.

Validation: **351/351 native tests passed** across 15 suites. **ESP32-S3 build passed**: RAM 242,544 bytes (74.0%), flash 1,048,137 bytes (16.0%). Logs: `.pio/fallback-tests.log`, `.pio/fallback-build.log`.

Changed production files: `MotionEstimator.h`, `Control/FlowVelocity.h`, `Control/FlowHold.h`, `SerialManager.cpp`, `Cli.h`, `Model.h`, `ModelConfig.h`, `Storage.h` under `lib/Espfc/src`. Tests updated in `test_flow_velocity`, `test_flow_hold` and `test_height_estimator`.
