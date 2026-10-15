# FLOW_HOLD layout 2

Mode **FLOW_HOLD=70**; **MOTOR_ALLOCATION=69**, **MOTOR_OUTPUT=71** remain separate.
This replaces the earlier FLOW_HOLD raw-X/Y layout. Keep build_info and
flow_hold_status with the BBL: debug mode number alone cannot identify the layout.

| debug | DIRECT | VELOCITY_PI |
|---|---|---|
| 0 | Roll-routed signed/deadbanded/LPF input, raw units | Lateral velocity, m/s ×1000 |
| 1 | Pitch-routed signed/deadbanded/LPF input, raw units | Longitudinal velocity, m/s ×1000 |
| 2 | Actually injected roll offset, degrees ×1000 | Same |
| 3 | Actually injected pitch offset, degrees ×1000 | Same |
| 4 | Flow sample age, ms | Same |
| 5 | Eligibility word | Same |
| 6 | Activity/state word | Same |
| 7 | Limits and rejection codes | Same |

Signed16 fields; float conversion saturates −32768..32767, nonfinite becomes 0.
Age saturates at 32767. Bias subtraction can exceed signed16: CLI retains floats.
The current ±5° correction fits. Numeric velocity without validity is not an
eligible control input. A zero input alone does not prove a valid measurement.

## Every flag

debug[5], bit=1 means satisfied:

| Bit | Condition |
|---|---|
| 0 | flow_hold_enable |
| 1 | calibration valid |
| 2 | flow sample valid |
| 3 | flow age below configured timeout |
| 4 | ANGLE active in existing FlowHold gate |
| 5 | armed |
| 6 | receiver channels valid, no RX loss |
| 7 | no RX failsafe, failsafe phase IDLE |
| 8 | existing `!isThrottleLow()` gate |
| 9 | roll stick centered |
| 10 | pitch stick centered |
| 11 | IMU valid/fresh, attitude finite |
| 12 | DIRECT, or PI sample heightValid |
| 13 | serial snapshot younger than 50 ms |
| 14 | actual combined receiver gate |
| 15 | reserved zero |

debug[6]: bit0 roll active AND ANGLE; bit1 pitch active AND ANGLE;
bit2 VELOCITY_PI (0 DIRECT); bit3 new UART sequence observed this iteration;
bit4 auto-zero enabled for this boot; bits5–6 calibration enum (0 IDLE,
1 COLLECTING, 2 COMPLETE, 3 FAILED); bit7 snapshot exists; bit8 velocity valid;
bit9 flow timing valid; bit10 gyro timing valid; bit11 rotation compensation valid;
bit12 airborne gate; bits13–15 reserved zero.

WAIT_SENSOR/WAIT_STATIONARY are COLLECTING sub-states, named in CLI. Bit3 includes
first observation and does not imply a filter update when disabled. Decimated
logging may miss the one-iteration flag. PI also requires matching revision,
freshness, timing, airborne gating and optional rotation validity; height alone
is insufficient. Per-axis stick override is independent.

debug[7]: bit0 active roll request clamped; bit1 active pitch request clamped;
bit2 injected offset nonfinite (encoded zero); bits3–8 roll reason;
bits9–14 pitch reason; bit15 reserved zero. Decode reasons with `(word>>3)&63`
and `(word>>9)&63`. Codes:

```text
0 none                       1 disabled
2 disarmed                   3 not_angle
4 receiver_failsafe          5 low_throttle
6 source_stale               7 imu_invalid
8 bias_uncalibrated           9 flow_invalid
10 flow_stale                11 pilot_override
12 zero_gain_or_limit        13 starting
14 waiting_new_flow          15 velocity_invalid
16 velocity_timing_invalid   17 rotation_invalid
18 waiting_velocity_or_gain  19 height_invalid
20 below_deactivate_height   21 below_activate_height
22 activation_dwell          23 not_ready
24 stale_or_calibration      25 height_or_imu_invalid
26 scale_unconfigured        27 flow_timing
28 attitude_or_yaw           29 rotation_unconfigured_or_timing
30 rotation_spike            31 velocity_outlier
32 priming                   63 unknown
```

The helper's unknown=255 is packed as63. The original controller selects the
primary reason; other failed basic conditions remain visible in debug[5].

## Data paths

DIRECT: signed UART → bias subtraction/finite handling → sensor invertX/Y →
per-sensor deadband → per-sensor LPF on new frames → signed gain → swap routing
with source gain/deadband/LPF → destination angle limit → ANGLE target addition.
debug[0/1] are routed LPF values BEFORE gain. CLI mapped_lateral/longitudinal are
BEFORE deadband/LPF. DIRECT has NO rotation or height compensation. Physical signs
require known sensor orientation and saved invert/swap/gain settings.

PI reuses estimator mapping, scale, height, optional roll/pitch rotational
subtraction and velocity filtering. Targets are zero; errors are minus velocity.
Actual P/I/error/unclamped/output variables are copied, not recalculated.
FLOWVEL exposes raw, mapped, rotational and translational values and gyro inputs.
Yaw rotation compensation is not implemented. Read estimator validity flags.

Controller::outerLoop captures base angles before actual addition, final angles
afterward, injected offsets, measured attitude/heading and outer-PID rate targets.
The existing mailbox publishes this completed coherent snapshot. CLI does not run
filters or controllers. In rate mode actual_angle=0 and diagnostic base/final/
injected angles are zero: they are not active zero-degree commands.

## CLI and scope

`flow_hold_status` is new, disarmed-only, and refuses competing capture/stream.
It queues one snapshot, pumping at most64 bytes per service call according to
availableForWrite. ARM or CLI exit cancels sending. No serial flush/wait is added.
FLOWHOLD reports raw/bias/corrected/deadbanded/filtered X/Y, mapping, gains, limits,
unclamped/clamped correction, P/I, pilot/base/final commands. FLOWVEL reports
estimator intermediates, actual used height/source/validity and velocities.
Additional lines provide frame counters/rate, calibration phase/reason/samples/
stddev/auto-zero, actual offsets, attitude/heading, rate targets, scales, override
and PI errors. These are controller-consumed sensor statistics, not live rereads.
`flow_calibration_status` additionally provides rejects, elapsed time and result.
`flow_debug` and `flow_hold_debug` remain available.

No quality/confidence semantics are known for this experimental UART protocol;
status prints quality=UNAVAILABLE. Undocumented protocol bytes may exist.

Eight channels cannot retain every raw/intermediate signal AND attitude target
time series. A later CLI snapshot does NOT reconstruct missing flight history.
Exact attitude/base/final-angle histories are not recoverable from gyro integration
or raw rcCommand; additional log fields/capture would be needed. This compact mode
does retain filtered input → applied offset → standard rate/PID → motor response.

Standard gyroADC/setpoint/axisP/I/D/F/rcCommand/motor fields are not disabled.
Existing field masks/sensor enables still apply. Setpoint is actual desiredRate
in degrees/s. rcCommand derives from inputBuffer, not processed ANGLE input.
There is no separate new axisSum: P+I+D+F is reconstructable but need not equal
limited/TPA-scaled mixer input. Yaw gyro/setpoint/I remain available; heading is CLI.
baroAlt remains conditional, in cm, and is not automatically FLOW height.
Height source:0 invalid,1 override,2 fused baro+IMU,3 filtered baro fallback.
No ToF/VL53L0X support was added.

## Motors

MOTOR_ALLOCATION is unchanged. Detailed scaling/bound flags require a second
comparable recording; separate flights are not synchronized. Earlier logging-only
work already removed analog 2000 clipping: header/sample use max(2000,maxThrottle),
bounded to signed16, preserving configured2100. Digital/DShot is unchanged.
MOTOR_OUTPUT [0..3] is outputUs after stop handling; [4..7] is driver write argument
(0 means no driver call). motor_output_status reports initialized driver settings,
not live register readback or a measured electrical pulse. No motor behavior changed.

## Test flight

1. Save build_info/configuration. `set debug_mode FLOW_HOLD`, then `save`.
2. Boot motionless; first check without props: calibration READY, valid=1,100 samples.
   Save flow_hold_status. FLOW enabling remains a separate setting.
3. Only with an otherwise verified, undamaged and controllable aircraft, short
   ANGLE hover in clear space. This change does not fix the previously reported
   damaged propeller or disarmed motor-start problem.
4. Briefly center sticks, observe drift, intervene immediately on instability.
   Do not permit a wall collision to obtain a longer log.
5. Land/disarm, download original BBL and decode. Inspect active/reason bits,
   input→offset sign, setpoint→gyro tracking, then motor bounds. Keep CLI/build info.
6. For allocation details repeat with MOTOR_ALLOCATION only if the aircraft is safe.

## Files and validation

This extension: Control/FlowHold.h, SerialManager.cpp, Controller.cpp,
Blackbox/FlowHoldDebug.h, Cli.h, test/test_flow_hold/test_flow_hold.cpp, this document.
Existing uncommitted auto-zero and motor-log work is retained. No PID, gain,
control gate, mixer, endpoint or driver behavior changes in this extension.
Diagnostics cost copying/formatting time; no hardware timing benchmark was run.
CLI queue uses8192 bytes. No flash or motor starts.

Full native suite:346/346 passed. ESP32-S3:SUCCESS.
Logs: `.pio/flow-hold-comprehensive-tests.log`, `.pio/flow-hold-comprehensive-build.log`.
