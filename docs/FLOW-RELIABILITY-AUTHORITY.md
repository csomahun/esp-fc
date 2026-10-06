# FLOW reliability and QUADX authority pass

## Scope and result

Implemented and host-tested; hardware acceptance rate, actual thrust response,
and the electrical cause of the previous I2C failures remain unproven.
No firmware was flashed. Motor order/pins, FLOW orientation/scales/rotation
coefficients, attitude/rate PID gains, receiver mapping, height observer,
AIRMODE activation gates, IR logic and stale-sensor flight safety were not retuned.
The deliberate flight-behavior change is QUADX desaturation, including AIRMODE OFF.

| Area | Result |
|---|---|
| FLOW timing/rejection | Exact timestamp-window integration replaces processing-loop accumulation; synthetic jitter/recovery passes. Needs hardware confirmation. |
| Cached velocity continuity | Preserved through rejected frames until existing timeout; next complete good frame can recover without re-priming the velocity filter. |
| Valid-but-unusable height | Uses existing fallback selection; estimator validity and FLOW usability are separate. |
| Mixer saturation | QUADX common-mode shift preserves differential when feasible; uniform R/P/Y scaling when infeasible. |
| Pitch authority diagnostics | New Blackbox mode and full CLI snapshot. |
| I2C failure observability | Per-address transaction metadata plus per-sensor freshness/failure counters; safety unchanged. |
| Calibration diagnostics | GOOD/NOISY/INVALID, range/duration/counts; optional persistent spread rejection. |
| FLOW persistence | Flight settings use existing storage; v6 appends optional spread threshold. |

## 1. Timing root cause and implementation

The old motion IMU mailbox used accelerometer sample identity/timestamps while
carrying the latest gyro value. FLOW rotation accumulated between processing
calls and reset when a FLOW frame was processed. Comparing only total durations
could reject ordinary scheduling jitter or accept intervals with wrong endpoints.
An 800 Hz controller iteration is not a FLOW measurement interval.

`Sensor/GyroSensor.cpp` publishes the timestamp of the filtered gyro sample.
`SensorManager.cpp` queues each new filtered gyro sample exactly once.
`FlowGyroWindow.h` contains a fixed 128-entry SPSC queue and a separate 128-point
consumer history. `SerialManager.cpp` drains it before processing FLOW. A frame
can wait nonblockingly up to 10 ms for its ending gyro bracket; no extrapolation
is performed. Overflow drops new queue entries and increments a diagnostic count.
At 800 Hz, 128 points cover approximately 160 ms; substantially faster gyro
configurations or long scheduling stalls can exhaust this history and reject data.

`MotionEstimator::onFlow` establishes consecutive FLOW timestamps.
`updateControlVelocity` integrates filtered roll/pitch gyro over exactly
`previous FLOW timestamp -> current FLOW timestamp`, with linearly interpolated
boundary rates and trapezoidal integration. Invalid/nonfinite gyro endpoints,
missing coverage, or segments longer than 10 ms reject the interval.
These are host sensor-read/UART-receive timestamps, not hardware-synchronized
exposure timestamps: unknown camera transport latency still needs measurement.

Processing order remains bias subtraction, rotational counts subtraction, axis
mapping, scale/height/dt conversion, velocity filtering, controller cache/PI.
Scales remain rad/count and rotation coefficients remain signed counts/radian.
The existing calibration, FLOW freshness/dt, height, attitude/yaw, gyro validity,
rotation configuration, finite-result and maximum-speed checks remain enforced.
The first failing condition is reported; counters are per processed FLOW frame,
not per 800 Hz controller iteration or malformed UART byte.

Rejection enum, in numeric order:

```text
0 ACCEPTED                     1 FLOW_SAMPLE_INVALID
2 FLOW_SAMPLE_STALE            3 FLOW_DT_INVALID
4 FLOW_DT_OUT_OF_RANGE         5 GYRO_SAMPLE_STALE
6 GYRO_TIMING_INVALID          7 GYRO_INTERVAL_MISMATCH
8 ROTATION_COMP_UNCONFIGURED   9 ROTATION_COMP_INVALID
10 HEIGHT_INVALID             11 CALIBRATION_INVALID
12 NONFINITE_RESULT           13 VELOCITY_OUT_OF_RANGE
14 SCALE_UNCONFIGURED          15 ATTITUDE_OR_YAW
16 ROTATION_SPIKE              17 FILTER_PRIMING
```

`flow_timing_status` reports received/accepted/rejected totals, per-reason totals,
queue drops, and the last rejected frame's FLOW/gyro dt, signed duration mismatch,
FLOW timestamp, requested gyro-window endpoints, gyro age, FLOW age and reason.
The last rejection remains visible after recovery. A duration mismatch of zero
alone does not prove a valid interval; inspect the reason and validity flags.

## 2. Height fallback

`usableEstimatorHeight` requires estimator validity, finite height, freshness
under 250 ms, and the existing control scaling domain: AIRMODE uses at least
0.05 m; otherwise the configured `flow_min_height`; both use `flow_max_height`.
This does not add an airborne threshold/delay to AIRMODE.

Priority: valid override, current usable estimate, last usable estimate no older
than 500 ms (floored to fallback), fixed fallback. Automatic fallback is restricted
to armed VELOCITY_PI. An explicit disarmed preview evaluates that selection
without updating control/cache state. A current usable 0.08 m is not floored;
an estimator-valid 0.005 m is unusable and can select the 0.30 m fallback.
Override priority and existing override semantics remain unchanged.

`flow_velocity_debug` exposes estimator validity/usability, selected height/source,
last usable height/age, fallback value/active state and armed-preview selection.
Preview source IDs: 0 invalid, 1 override, 2 fused estimator, 3 barometer fallback,
4 last valid, 5 last valid floored, 6 fixed fallback.

## 3. Mixer audit and fix

Source path: rate PID output -> `Output/Mixer.cpp::updateMixer` stabilized R/P/Y
mix -> throttle limit -> desaturation -> other channel/throttle contributions ->
motor limit -> `writeOutput` stop/safety handling -> final normalized clamp ->
configured motor endpoint mapping -> output driver.

Unchanged QUADX coefficients, after the existing yawReverse selection:

```text
M1 right rear  = T - R + P - Y
M2 right front = T - R - P + Y
M3 left rear   = T + R + P + Y
M4 left front  = T + R - P - Y
```

Negative mixer P increases fronts and decreases rears, as verified physically.
Previously AIRMODE OFF clipped individual outputs. AIRMODE ON constrained
collective using half the correction span, assuming symmetric extrema; yaw can
make those extrema asymmetric. Motor limiting occurred afterward, losing more
differential at reduced limits. Overrange normalization also failed to center
asymmetric correction extrema.

New QUADX logic uses actual correction min/max and actual motor-limit upper bound.
If their span fits, clamp collective to `[lower-min, upper-max]`, the nearest
feasible collective. If it cannot fit, uniformly scale R/P/Y to the available
span first, then choose feasible collective. Pitch is preserved ahead of requested
collective where possible; pitch is NOT specially prioritized over roll or yaw.
All three share proportional reduction when full requested differential is
physically impossible. One saturated front motor causes a common shift across all
four, preserving every pairwise difference unless span scaling is necessary.
Other mixer types retain their previous algorithm. Final limiting, motor stop,
arming safety and the existing global PID saturation/integrator policy remain.

Examples below use 1000..2000 endpoints; actual idle/endpoints can differ:

| Requested case | Old | New |
|---|---|---|
| Rear1900/front2050, AIRMODE OFF | Rear1900/front2000 | Rear1850/front2000 |
| Same, AIRMODE ON | Rear1850/front2000 | Same |
| R=.2,P=-.15,Y=-.1,T=.95, OFF | 1850,1900,1950,2000 | 1650,1700,1750,2000 |
| Same, ON | 1700,1750,1800,2000 | 1650,1700,1750,2000 |
| R=.8,P=-.7,Y=-.4,T=.95, ON | 1133,1333,1400,2000 | 1000,1200,1267,2000 |
| Pure pitch case, motor limit80%, ON | All1800 | 1650,1800,1650,1800 |

Applied mixer pitch is `(M1-M2+M3-M4)/4` in normalized pre-PWM units.
It describes the desaturated mixer output, not measured torque or post-disarm
motor output. Always check standard motor/armed fields too. Digital motor commands
alone cannot prove motor RPM, thrust balance, center of gravity or prop condition.

## 4. Exact new Blackbox maps

Both modes append enum values; existing mode numbers are not renumbered. Fields
are signed int16 and saturate at their limits. Only one debug mode is recorded
at a time. Select by the exact names below.

| Index | `FLOW_TIMING` | `PITCH_AUTHORITY` |
|---|---|---|
| debug[0] | FLOW dt, 10 us units | Desired pitch, degrees x100 |
| debug[1] | Covered gyro dt, 10 us units | Measured pitch, degrees x100 |
| debug[2] | gyro dt minus FLOW dt, us | Desired pitch rate, deg/s |
| debug[3] | Gyro age at frame processing, ms | Measured gyro pitch rate, deg/s |
| debug[4] | Rejection enum above | Requested mixer pitch x1000 |
| debug[5] | Cached accepted velocity age, ms | Applied mixer pitch x1000 |
| debug[6] | Incoming velocity sequence, low15 bits | Collective shift x1000 |
| debug[7] | Validity bits below | Saturation bits below |

FLOW_TIMING bits: 0 FLOW timing valid; 1 gyro interval valid; 2 rotation valid;
3 incoming velocity valid; 4 cached velocity valid for control; 5 correction held
from last accepted sample. Frame diagnostics repeat between FLOW frames; use
sequence changes when counting frames rather than counting Blackbox rows.

PITCH_AUTHORITY bits: 0 requested output exceeded upper bound; 1 requested output
fell below lower bound; 2 R/P/Y span was scaled; 3 actual mixer AIRMODE active.
These saturation bits describe the request before desaturation, not residual
clipping. Desired-minus-measured fields provide angle/rate errors.

Standard Blackbox gyro, RC command, PID P/I/D/F and motor fields supplement the
eight debug fields. The mode supplies pitch attitude/setpoint explicitly. The
`pitch_authority` CLI snapshot additionally prints pilot pitch, FLOW offset,
angle/rate errors, PID terms/output, R/P/Y contributions, collective request/result,
shift/scale, bounds flags and all four motor outputs. The CLI snapshot is not a
replacement for synchronized in-flight Blackbox recording. Separate pilot and
FLOW contributions are not both dedicated fields in PITCH_AUTHORITY; the final
desired angle is recorded directly. Use FLOW_PITCH in a separate diagnostic run
when the individual FLOW contribution is the primary question.

## 5. I2C diagnosis and safety

`i2c_health` retains per-sensor sample freshness, failure totals/consecutive counts,
and recovery history. It now adds per-sensor last failure time, role-to-bus-address
mapping, and up to eight per-address transaction records: last success/failure,
total/consecutive failures, last error/register, read/write operation, failed read
stage, failed read duration and timeout count. Shared addresses represent one
device; sensor-role counters distinguish logical sampling failures.

Operation IDs: 1 read, 2 write. Read stages: 1 register-pointer transaction,
2 requestFrom, 3 byte drain. Write-stage/duration metadata are zero (not measured).
Errors: 0 none, 1 TX buffer, 2 address NACK, 3 data NACK, 4 bus busy,
5 clock timeout, 6 short read, 7 identity mismatch.

Register-pointer write/endTransmission failure prevents a subsequent read.
Short requestFrom/drain results do not copy partial values to sensor buffers.
Write failures propagate; null nonempty write buffers reject safely. A failed
sensor read does not advance its freshness timestamp. Existing EspWire timeout
details remain available through bus status.

The 25 ms stale-gyro disarm/latch remains. Recovery remains disarmed-only,
bounded to three attempts spaced at least one second apart, with the existing
healthy-sample budget reset and gyro identity verification. Recovery resets the
software bus and probes identity; it is not a complete sensor-register reload
after a sensor power brownout. Nothing in these tests proves EMI, power, wiring,
or a specific sensor defect. I2C_HEALTH Blackbox mapping is unchanged; CLI metadata
provides the additional per-device details.

## 6. Zero calibration and persistence

Existing 100-sample bias/stddev calculation, startup scheduling/retries and finite
guards remain. `flow_calibration_status` and new alias `flow_calibration_quality`
report accepted/rejected samples, bias/stddev, min/max per axis, duration, validity,
result and quality. Stationarity remains the user's startup/bench assumption.
GOOD means valid calibration and both population stddev <=100 raw counts;
NOISY means valid but above that diagnostic boundary; INVALID means no valid bias.
This assessment is not a physical velocity-accuracy claim.

`flow_zero_max_stddev` is optional spread rejection in raw counts: 0 disables
spread rejection (default); positive values reject if either stddev exceeds it.
NaN/Inf remains invalid. Invalid calibration still blocks FLOW control.

Persistent flight settings audited:

| Storage block | CLI parameters |
|---|---|
| FlowHoldSettings | flow_hold_enable; flow_hold_kp_x/y; flow_hold_deadband_x/y; flow_hold_lpf_hz_x/y (flow_hold_lpf_hz aliases X); flow_hold_max_roll_deg/max_pitch_deg; flow_hold_swap_xy; flow_hold_invert_x/y; flow_hold_stick_deadband; flow_hold_sample_timeout_ms |
| FlowVelocitySettings | flow_hold_control_mode; flow_scale_x/y; flow_rot_comp_enable; flow_rot_x_roll/x_pitch/y_roll/y_pitch; flow_vel_kp_x/y; flow_vel_ki_x/y; flow_vel_i_limit_x/y; flow_vel_max_roll_deg/max_pitch_deg; flow_vel_lpf_hz; flow_vel_max_mps; flow_height_override_m; flow_min_height; flow_max_height |
| HeightSettings | flow_hold_activate_height_m; flow_hold_deactivate_height_m; flow_hold_activate_delay_ms, and existing height_* configuration |
| Appended fields | flow_height_fallback_m; new flow_zero_max_stddev |

`Model::preSave` copies the runtime working configuration into ModelConfig; normal
ConfigStorage EEPROM serialization writes it; load validation and `postLoad`
restore it. v6 adds exactly one float (4 bytes) after the v5 layout. Exact same-target
v1-v5 prefix layouts migrate with missing fields defaulted; v5 gets threshold0.
Unknown version/size is rejected, invalid blocks use existing safe validation.
Old firmware is not guaranteed to read v6. Fresh FLOW enable remains0.

Runtime-only: bias/calibration state, caches, filter/PI state, capture buffers,
streams, counters; `flow_stream_hz` is diagnostic cadence.
`flow_vel_correction_gain` affects the separate diagnostic world-velocity fusion,
not the VELOCITY_PI control path, and remains runtime-only. Numeric tuning limits
are unchanged in this pass, including existing VELOCITY_PI correction limits;
their separate removal has not been assumed or silently implemented here.

## 7. Commands and build identity

Commands to inspect the firmware (not run against hardware in this task):

```text
build_info
flow_timing_status
flow_velocity_debug
pitch_authority
i2c_health
flow_calibration_quality
flow_calibration_status
get flow_
```

Choose one Blackbox run configuration:

```text
set debug_mode = FLOW_TIMING
save
```

For the authority run instead:

```text
set debug_mode = PITCH_AUTHORITY
save
```

Optional calibration threshold syntax (0 restores permissive default):

```text
set flow_zero_max_stddev = 0
save
```

After a user-selected configuration change, save/reboot/get the exact changed
parameter to verify restoration. No flight tuning values were applied here.

ESP32-S3 `build_identity.py` generates a header with git revision/dirty indication
and a source fingerprint including project source files and build configuration.
`build_info` reports that, compile date/time, schema6 and feature identifier.
The fingerprint is not a binary or toolchain hash. It includes untracked source;
the git dirty suffix itself tracks modifications to tracked files. The script
does not define legacy ESPFC_REVISION, which also changes development defaults.
The CLI banner/MSP identity format remains compatible.

## 8. Files and validation

This pass changed the following implementation paths (the repository also contains
earlier uncommitted work, which is not attributed to this pass):

- Timing: `lib/Espfc/src/FlowGyroWindow.h` (new), `MotionEstimator.h`,
  `SensorManager.h/.cpp`, `Sensor/GyroSensor.cpp`, `SerialManager.h/.cpp`,
  `Control/FlowVelocity.h`, `Model.h`, `SensorHealth.h`.
- Mixer: `lib/Espfc/src/Output/Mixer.cpp`, runtime diagnostics in `Model.h`.
- CLI/Blackbox: `lib/Espfc/src/Cli.h`, `Blackbox/Blackbox.cpp`,
  `ModelConfig.h`, `lib/betaflight/src/platform.h`.
- I2C: `lib/Espfc/src/Device/BusI2C.cpp`, `Device/I2cTransaction.h`, `SensorHealth.h`.
- Calibration/configuration: `MotionEstimator.h`, `Control/FlowHold.h`,
  `ModelConfig.h`, `Model.h`, `Storage.h`, `Cli.h`.
- Build identity: `build_identity.py` (new), `platformio.ini` ESP32-S3 script entry.
- Tests: `test/test_fc/test_fc.cpp`, `test/test_flow_velocity/test_flow_velocity.cpp`,
  `test/test_flow_hold/test_flow_hold.cpp`, `test/test_i2c_health/test_i2c_health.cpp`.
- Documentation: `docs/FLOW-RELIABILITY-AUTHORITY.md` and corrected calibration
  criteria in `docs/FLOW-STARTUP-CALIBRATION.md`.

Focused regression coverage includes 800 Hz gyro/controller processing with
35/40/47/37.5/41.25 ms FLOW intervals, analytic integration oracle, isolated and
consecutive bad intervals, next-good recovery, cache continuity/timeout, clock
rollover, queue overflow, unusable-height preview/fallback, calibration quality
and v5 migration. Mixer tests exercise actual mixing and final motor output for
upper/lower pitch saturation, reverse pitch, roll, roll+pitch, asymmetric R/P/Y,
overrange scaling and reduced motor limits, with AIRMODE on/off coverage and
requested/applied diagnostic assertions. I2C tests verify operation metadata and
existing failure/safety behavior. Existing persistence tests save/reload settings
and verify runtime bias resets.

Complete native suite: 362/362 passed (`.pio/reliability-tests.log`). Additional
final mixer diagnostic assertions: 30/30 passed (`.pio/reliability-mixer-tests.log`).
ESP32-S3 build: SUCCESS (`.pio/reliability-build.log`). Verified the generated
git identity and source fingerprint `a095e4abaa27531e` are present in firmware.bin.
The Arduino framework emits its existing uartSetPins return-without-value warning.

Remaining hardware work: measure new FLOW acceptance/rejection ratios and queue
drops; compare gyro/FLOW interval alignment during rotation; confirm saturation
shift versus physical response using PITCH_AUTHORITY plus motor/PID fields; read
I2C failure metadata after a fault. None of the host tests certifies hover stability
or identifies the electrical fault. Motor differential now survives software
desaturation when feasible, but adequate physical pitch torque remains unproven.
