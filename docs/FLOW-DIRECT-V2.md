# Existing DIRECT FLOW HOLD: two-axis review and signed gains

## Architecture found before this change

This working tree already contains V2, not only X-only V1. FlowHoldSettings already
persists kpY/deadbandY/lpfHzY/maxPitch, swapXY and per-source inversion. FlowHold
has independent live X/Y filters and separate disarmed preview filters. Controller
outerLoop adds both returned offsets to desiredAngle before the existing attitude
PIDs. SerialManager publishes raw/bias/validity/config/IMU data through a coherent
mailbox; diagnostics consume the telemetry mailbox.

Device/FlowUart.h decodes the existing 14-byte 77 0E ... 99 UART protocol, including
signed little-endian raw and repeat X/Y. Unknown bytes are retained for diagnostics,
not interpreted as quality. UART baud/pins use the existing serial configuration
(the user's installed setup is 115200 baud and RX GPIO7); none were changed.
MotionEstimator retains the existing 100-sample stationary zero calibration and
startup retry logic. Bias is runtime state, not saved calibration.

The additional VELOCITY_PI estimator path already exists. It is distinct from
DIRECT and has height/rotation-related requirements. DIRECT does not gate control
on height, the airborne detector, or velocity-estimator validity, and does not
apply rotation compensation or integrate position. Existing height/IR diagnostics
were neither added nor removed. No IR/rangefinder hardware is required for DIRECT.

## Minimal changes

* Existing flow_hold_kp_x and flow_hold_kp_y now accept finite signed values in
  [-1,1], including through EEPROM validation. Existing positive values behave
  identically. No configuration fields/layout/schema were added.
* Malformed header/footer and incomplete-frame timeout now invalidate the previous
  sample immediately. Previously a malformed frame could leave that old sample
  valid until a later timeout. Frame decoding, resynchronization, counters and
  opaque-field interpretation are unchanged. The next accepted frame restores
  validity. Invalid flow clears both live corrections on the next controller
  observation; mailbox scheduling is not instantaneous electrical shutdown.
* Debug/stream append explicit activity, sample and override aliases. No old
  diagnostic command or field was removed.

## Exact DIRECT equations

For source j = X or Y:

    corrected_j = raw_j - bias_j
    signal_j = invert_j ? -corrected_j : corrected_j
    deadbanded_j = sign(signal_j) * max(abs(signal_j)-deadband_j, 0)
    alpha = dt / (dt + 1/(2*pi*lpf_hz_j))
    filtered_j = previous_filtered_j + alpha*(deadbanded_j-previous_filtered_j)
    correction_j = clamp(kp_j * filtered_j, -destination_limit, +destination_limit)

Filtering advances on fresh frame sequence numbers with elapsed host sample time.
The established X path applies deadband BEFORE LPF; this ordering is deliberately
preserved for both axes instead of silently changing the existing response.
With swap_xy=0, X feeds roll and Y feeds pitch. Existing optional swap/invert
settings remain supported. With swap enabled, source gain/filter/deadband follow
that source, destination limits and pilot override follow the controlled axis.

    final_roll_angle = pilot_roll_angle + radians(roll_correction_deg)
    final_pitch_angle = pilot_pitch_angle + radians(pitch_correction_deg)

Injection is in Controller::outerLoop before outerPid.update. DIRECT does not
change gyro/rate PIDs, motor mapping, mixer scales or allocator behavior.

## Defaults and gates

Defaults: enable=0; kp_x=kp_y=0; deadband_x=deadband_y=0; X/Y LPF=3 Hz;
max_roll_deg=max_pitch_deg=1; stick_deadband=0.05; sample_timeout_ms=120;
control_mode=DIRECT; swap/invert flags=0. Saved values are preserved, not reset.
flow_hold_lpf_hz remains an alias for the existing X cutoff; use
flow_hold_lpf_hz_y for Y. Gains are degrees per filtered raw-flow count, not SI
velocity gains. Y sign is intentionally not selected automatically.

Live correction requires enabled, armed, ANGLE, valid RX/no failsafe, throttle
above minCheck, completed zero calibration, fresh valid flow, and valid finite
attitude/IMU. The serial heartbeat and IMU must be under 50 ms old. Existing flow
freshness is strictly age < timeout (exactly 120 ms is rejected at default).
Leaving any shared gate resets both corrections/filters. Zero gain yields zero
correction on that axis. Roll override resets only the roll destination; pitch
override resets only pitch. Returning to center waits for fresh frames to prime
and update the reset filter, avoiding reuse of the old offset.

## Diagnostics and bench use

Existing commands remain: flow_reset, flow_zero_reset, flow_calibrate_zero,
flow_debug, flow_estimator_reset, flow_estimator_debug, flow_estimator_stream,
flow_hold_debug and flow_hold_stream. FLOWHOLD output already includes raw_x/y,
bias_x/y, corrected_x/y, deadbanded_x/y, filtered_x/y, both corrections, inactive
reasons, pilot stick positions, and base/final angle targets.

New appended aliases:

* x_active/y_active: live source-axis activity (destination activity if swap=0).
* sample_valid: parser sample validity; consult age and active gates as well.
* sample_age_ms: elapsed age of the most recent decoded sample.
* roll_stick_override/pitch_stick_override: stick outside its centered deadband
  (including nonfinite pilot inputs).

The debug command and stream share the same newline-terminated FLOWHOLD formatter.
Disarmed preview_* fields are separate diagnostic calculations; live corrections
remain zero when disarmed. Final target fields describe the FLOW calculation in
ANGLE; do not interpret them as active attitude commands in rate mode.

After installing firmware yourself, inspect saved settings first:

    get flow_hold_
    flow_debug
    flow_hold_debug

For height-independent operation select DIRECT, not VELOCITY_PI. Conservative
configuration (gains intentionally zero pending sign/response verification):

    set flow_hold_control_mode DIRECT
    set flow_hold_enable 0
    set flow_hold_swap_xy 0
    set flow_hold_invert_x 0
    set flow_hold_invert_y 0
    set flow_hold_kp_x 0
    set flow_hold_kp_y 0
    set flow_hold_lpf_hz 3
    set flow_hold_lpf_hz_y 3
    set flow_hold_max_roll_deg 1
    set flow_hold_max_pitch_deg 1
    save

With props removed and aircraft stationary, run flow_calibrate_zero and verify
completion with flow_estimator_debug. Use flow_hold_debug or flow_hold_stream 10
(on the supported hardware UART CLI) to inspect each translation axis. A small
nonzero signed gain is needed for the disarmed preview to show an offset; changing
a gain's sign reverses its offset. Verify physical Y direction before choosing
its gain sign. Enable live FLOW HOLD only after that check, in ANGLE. This change
does not select nonzero gains, enable hardware settings, or flash firmware.

## Verification

Existing parser/calibration test bodies remain unchanged. Added tests check
malformed-frame invalidation/recovery, signed gains and persistence, height-free
DIRECT operation, independent pilot override and actual controller target isolation.
Existing tests cover both signs, bounds, zero gains, stale/invalid samples,
disarm/mode/receiver/throttle gates, preview separation and motor allocation.
Logs: .pio/flow-direct-v2-tests.log and .pio/flow-direct-v2-build.log.

Result: 336/336 native tests passed. ESP32-S3 build SUCCESS; RAM
199448/327680 bytes, flash 1029425/6553600 bytes. Nothing flashed.
