# FLOW HOLD V1: empirical camera X / roll drift suppression

Historical V1 guide. Current two-axis implementation, configurable camera mapping
and disarmed preview are documented in [FLOW-HOLD-V2.md](FLOW-HOLD-V2.md).

This is a P-only, Angle-mode roll offset for low-speed near-ground operation
(intended trial range roughly 0.3–1.5 m). It is not a position controller or a
calibrated velocity controller. Height and flow_scale_x/y do not enter its law.
The experimental velocity estimator, barometer, sensor drivers, receiver,
arming logic, PID internals, mixer and motor drivers are unchanged.

## Runtime settings

Use the existing `set <name> <value>` and `get <name>` CLI conventions.
These fields live outside EEPROM ModelConfig; reboot clears them. Saving the
normal configuration does not persist them. Invalid/nonfinite values are rejected.

| Setting | Default | Accepted range |
| --- | ---: | --- |
| flow_hold_enable | 0 | integer 0 or 1 |
| flow_hold_kp_x | 0 | 0–1 degrees per corrected count |
| flow_hold_deadband_x | 0 | 0–32768 counts |
| flow_hold_lpf_hz | 3 | 0.1–10 Hz |
| flow_hold_max_roll_deg | 1 | 0–5 degrees |
| flow_hold_stick_deadband | 0.05 | 0–0.2 normalized roll input |
| flow_hold_sample_timeout_ms | 120 | integer 20–150 ms |

`flow_hold_debug` prints one controller snapshot. `flow_hold_stream 10` prints
the same fields through the existing nonblocking bounded UART TX infrastructure
for ten seconds, then prints `FLOW hold stream AUTO STOP, duration=10 s`.
Duration accepts whole seconds 1–3600. It shares the existing diagnostic stream
slot/rate (`flow_stream_hz`, default 5 Hz, range 1–20). Starting it replaces the
previous stream. Stopping telemetry does **not** disable the controller; use
`set flow_hold_enable 0`. Existing estimator/packet stream commands remain.
`snapshot_age_ms` exposes delayed telemetry; the controller's safety decisions
run independently of serial output and backpressure.

## Control path and sign

SerialManager snapshots raw sample X, calibrated bias, timestamps, validity and
runtime settings into a nonblocking mailbox. Controller owns all hold filter
state. The law is:

```
corrected = raw_x - calibrated_bias_x
preprocess(corrected)                    // identity; future rotation compensation
deadbanded = sign(corrected) * max(abs(corrected) - deadband, 0)
filtered += alpha * (deadbanded - filtered)
alpha = dt / (dt + 1/(2*pi*lpf_hz))
offset_deg = clamp(kp_x * filtered, -max_roll_deg, max_roll_deg)
```

The existing FilterStatePt1 utility uses actual elapsed time between new camera
frames, not the control-loop period. Repeated frames never advance the filter.
No I/D term, height multiplication, cumulative flow, velocity conversion or
rotation compensation is applied.

Controller::outerLoop adds radians(offset_deg) to desiredAngle.x immediately
before outerPid[ROLL].update. Pitch/yaw/throttle paths are unchanged. Zero offset
does not even add zero to the original angle, preserving the disabled path.

Source sign trace: Controller uses positive roll input directly for the positive
roll angle; Pid uses setpoint minus measurement; Mixer::updateMixer takes roll
output without reversal; the QUADX table assigns -100 to right motors and +100
to left motors. Thus positive roll is right wing down. Measured right drift has
negative corrected X, so **positive Kp** produces negative roll / left correction.
Left drift produces positive roll / right correction. Custom mixer/camera mounting
still requires the physical bench check; the experimental velocity transform is
deliberately unchanged.

## Activation and removal

All of these must hold:

- Enabled; nonzero gain and correction limit.
- Armed, Angle mode, non-gimbal mixer.
- Valid receiver channels, no RX loss/failsafe, failsafe phase IDLE.
- Throttle above the existing minCheck threshold.
- Valid diagnostic IMU/attitude snapshot younger than 50 ms and finite current
  Euler attitude. Existing diagnostic validity requires supported fusion output.
- Successful zero-bias calibration; no calibration currently collecting.
- Active flow port, parser-valid sample, finite corrected X, sample younger than
  configured timeout (120 ms default).
- Serial-to-controller heartbeat younger than 50 ms.
- Absolute normalized pilot roll no greater than stick deadband.

These gates are checked every controller iteration. Failure removes the offset
and clears hold state immediately; no prior correction survives. Enable/config
changes and changed bias also clear state. After a reset the current old sample
is ignored; the first new sample establishes time with zero output, and the next
new sample starts the PT1 from zero. This prevents a retained-state kick but is
not a separate slew-rate limiter. Pilot override is tested every control loop,
even between camera frames. Returning the stick to center follows the same fresh
sample startup. Failsafe/arming itself is never changed.

The existing parser's validity describes framing, not optical tracking quality:
unknown sensor fields are not invented into quality flags. Rotation-induced flow
and nonlinear high-speed response remain limitations of this V1.

## Motor-disabled bench procedure

1. Remove propellers and physically disconnect motor/ESC power (power the FC and
   sensors separately). Keep receiver operation normal. Verify existing Angle
   attitude and camera orientation first.
2. Leave `flow_hold_enable 0`. Complete the existing `flow_calibrate_zero` procedure
   on a stationary, textured surface; confirm calibrated bias with estimator debug.
3. Set gain 0, LPF 3, max roll 1, stick deadband 0.05, timeout 120. Enable hold and
   run `flow_hold_stream 10`. Disarmed operation must always show zero correction
   and reason `disarmed`; it is not an armed-control preview mode.
4. For an armed bench test, use the normal receiver/arming procedure **with motor
   power physically disconnected**, before entering CLI. CLI entry inhibits a
   subsequent arm; do not bypass that protection. Recalibrate/configure runtime
   settings after any reboot. Check `armed=1`, Angle mode, valid RX/IMU, and lift
   the throttle just past minCheck. Keep Kp zero initially.
5. Set `flow_hold_kp_x 0.01` as a small starting bench value, not a flight-tuned
   gain. Run ten-second captures. Translate the level camera slowly right: negative
   corrected X must produce negative roll offset. Translate left: positive offset.
   Confirm the actual desired-angle direction and the ±1 degree clamp.
6. Move roll stick outside 0.05: offset must immediately become zero. Recenter:
   it must restart from zero with new samples. Disconnect the flow data input:
   stale data must remove correction within 120 ms. Covering the camera alone
   may still produce parser-valid frames and is not a reliable stale-data test.
   Disarm and verify zero.
7. Set `flow_hold_enable 0` when finished. Reboot also restores disabled defaults.

Important existing CLI lifecycle: `exit` reboots and loses runtime settings;
Ctrl-D leaves CLI without reboot but does not clear its arming-inhibit flag.
This task intentionally does not change that behavior or add a flight activation
switch. V1 is therefore delivered for the above already-armed, motor-isolated
bench validation; a normal pre-arm tuning/activation workflow needs a separately
designed control interface before routine flight use.

## Files in this change

- `lib/Espfc/src/Control/FlowHold.h`: runtime settings, controller, telemetry.
- `lib/Espfc/src/Controller.h`, `Controller.cpp`: controller-owned hold state and
  additive roll-angle injection before the existing outer PID.
- `lib/Espfc/src/Model.h`: runtime configuration and task mailboxes.
- `lib/Espfc/src/SerialManager.cpp`: coherent input publication and telemetry read.
- `lib/Espfc/src/Cli.h`: settings, one-shot debug, timed hold stream.
- `lib/Espfc/src/MotionStream.h`: hold row formatting using existing bounded TX.
- `test/imu.ini`, `test/imu_sources.py`: include real controller dependencies and
  the hold test suite in the focused host build.
- `test/test_flow_hold/test_flow_hold.cpp`: gate, filter, sign, stream and real
  controller/mixer/motor-command regression tests.
- `test/test_flow_hold/mixer_host.cpp`: unchanged production mixer compiled for
  host tests, with a Windows ArduinoFake size_t startup-log adapter only.
- `docs/FLOW-HOLD-V1.md`: this guide.

No existing diagnostic estimator equations or flight-control internals changed.

## Validation

- `pio test -c test/imu.ini -e native`: **92/92 passed** (71 existing + 21 new).
  Includes the real outer/inner PID pipeline, real mixer outputs and computed
  motor commands with drivers disconnected, plus gates, sign, clamp, startup,
  actual sample dt, clock rollover and nonblocking timed telemetry.
- `pio test -e native`: all 11 suites attempted; generic native compilation is
  blocked by the pre-existing Windows ArduinoFake Print/String overload ambiguity
  for size_t/unsigned long long in CLI and Logger. This is not an all-suite pass.
- `pio run -e esp32`: successful. Flash 1,002,197 / 1,048,576 bytes (95.6%);
  RAM 84,192 / 327,680 bytes (25.7%).
- Firmware was **not flashed**. Hardware sign/stability validation remains a
  bench task. Logs: `.pio/flow-hold-tests.log`, `.pio/flow-hold-all-native.log`,
  `.pio/flow-hold-build.log`.
