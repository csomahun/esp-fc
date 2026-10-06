# FLOW HOLD V2: two axes with explicit camera mapping

The DIRECT path described here remains available. For the selectable velocity PI, rotational calibration/capture and logging extension, see [FLOW-VELOCITY-HOLD.md](FLOW-VELOCITY-HOLD.md).

For silent disarmed recording and post-capture output on native USB or UART,
see [FLOW-HOLD-CAPTURE.md](FLOW-HOLD-CAPTURE.md).

Disabled in a fresh/default configuration. All FLOW HOLD settings now persist
through normal CLI `save` and reboot; see [FLOW-HOLD-PERSISTENCE.md](FLOW-HOLD-PERSISTENCE.md).
Calibration bias and controller/preview state remain temporary. V2 does not modify the experimental velocity estimator, motor
pins, mixer, receiver, fusion, underlying PID code or flight-mode logic.

## What source inspection establishes (and does not)

`Device/FlowUart.h::push` accepts the existing 14-byte `77 0E ... 99` framing.
It decodes signed little-endian int16 X from offsets 2–3 and Y from 4–5; repeats
are at 7–8 and 9–10. `signedLE` subtracts 65536 when the sign bit is set. There
is no camera orientation metadata, axis swap, sign inversion, board rotation,
sensor alignment or coordinate transform on these fields before FlowHold.
SerialManager snapshots raw X/Y and the existing calibrated X/Y biases.

These are reverse-engineered candidate motion fields. The repository does not
establish a manufacturer-defined aircraft direction, tracking quality, checksum
or exact physical units. Names X/Y alone cannot prove lateral/longitudinal axes.
The experimental estimator has a separate provisional axis transform; FlowHold
does not consume that transform or its velocity estimates.

V1 assumed X was lateral, based on the earlier hand measurement that rightward
motion produced negative corrected X. The new forward/backward flight behavior
does not establish the current sensor mounting or Y sign. It also does not prove
that roll injection secretly writes pitch: source injection is explicitly X/roll
in V1. Incorrect feedback orientation, rotation-induced flow and coupled aircraft
dynamics remain possible causes; inspect level hand motion before enabling hold.

**Actual signs of camera X/Y for the current mounting remain a hardware
measurement, not a conclusion of this software change.** Raw values may retain
either sign because of bias: compare `raw_x - bias_x` / `raw_y - bias_y`, not raw
sign alone. A motion-free transverse component should be near its bias.

## Mapping and control law

```
corrected_x = raw_x - bias_x
corrected_y = raw_y - bias_y
sx = invert_x ? -corrected_x : corrected_x
sy = invert_y ? -corrected_y : corrected_y

swap_xy=0: mapped_lateral=sx, mapped_longitudinal=sy
swap_xy=1: mapped_lateral=sy, mapped_longitudinal=sx
```

Mapped telemetry reports these components BEFORE deadband/filter/gain.
For each sensor component independently: soft deadband, PT1 using actual new
sample dt, its own Kp, then the destination aircraft-axis clamp. X/Y gains,
deadbands and LPFs stay with the SENSOR component when swapped. Roll/pitch clamps
and pilot stick gates stay with the AIRCRAFT axis. For example, with swap=1 and
kp_y=0, Y contributes no roll correction; a nonzero kp_x may contribute pitch.

Inversion is applied BEFORE swap and applies to the original sensor axis.
`filtered_x/y` and `deadbanded_x/y` refer to these sign-adjusted sensor components
in the actual control path, not world velocity. Positive mapped lateral requests
positive/right roll; positive mapped longitudinal requests positive/nose-down
pitch (forward). Negative values request left roll and nose-up/backward pitch.
The default swap=0 and inversions=0 preserve V1's X-to-roll behavior.

Controller::outerLoop adds the two returned offsets in radians to desiredAngle.x
and desiredAngle.y immediately before the existing outer attitude PIDs. Rate PID,
mixer, motor mapping and measured attitude are untouched. No height, flow scale,
integrated displacement or I/D term is used. Preprocessing retains the rotation
compensation TODO; no gyro compensation is invented here.

## CLI settings and bounds

Use `set <name> <value>` / `get <name>`.

| Setting | Default | Allowed |
| --- | ---: | --- |
| flow_hold_enable | 0 | integer 0/1 |
| flow_hold_kp_x | 0 | 0–1 degrees/count |
| flow_hold_kp_y | 0 | 0–1 degrees/count |
| flow_hold_deadband_x | 0 | 0–32768 counts |
| flow_hold_deadband_y | 0 | 0–32768 counts |
| flow_hold_lpf_hz_x | 3 | 0.1–10 Hz |
| flow_hold_lpf_hz_y | 3 | 0.1–10 Hz |
| flow_hold_max_roll_deg | 1 | 0–5 degrees |
| flow_hold_max_pitch_deg | 1 | 0–5 degrees |
| flow_hold_swap_xy | 0 | integer 0/1 |
| flow_hold_invert_x | 0 | integer 0/1 |
| flow_hold_invert_y | 0 | integer 0/1 |
| flow_hold_stick_deadband | 0.05 | 0–0.2 normalized |
| flow_hold_sample_timeout_ms | 120 | integer 20–150 ms |

Legacy `flow_hold_lpf_hz` remains an alias of `flow_hold_lpf_hz_x`, not a setter
for both axes. Invalid/nonfinite/out-of-range values leave configuration unchanged.

## Gates and reset behavior

Applied corrections require master enable, armed, Angle mode, non-gimbal mixer,
valid receiver without failsafe/RX loss, throttle above minCheck, completed bias
calibration (not collecting), parser-valid flow younger than the configured timeout,
valid fresh IMU/finite attitude, and a serial input heartbeat younger than 50 ms.
IMU freshness is also 50 ms, using the existing diagnostic validity definition.

Each axis additionally requires its relevant stick centered and nonzero source
gain/destination clamp. Roll override clears only the source routed to roll;
pitch override clears only the source routed to pitch, including when swapped.
Common gate failure clears both immediately on the controller iteration. A
configuration/mapping change clears both histories. Bias changes reset their
source history. Current samples are discarded on reset; one subsequent new frame
primes time, the following frame starts PT1 from zero. No stale correction is held,
and no disarmed preview history is transferred into armed control.

## Debug, timed streaming and disarmed preview

```
flow_hold_debug
flow_hold_stream 10
```

Existing commands are extended; no new arming or flight-mode command is added.
Stream rate remains `flow_stream_hz` (default 5 Hz), duration 1–3600 seconds, with
the same nonblocking TX chunks/backpressure and auto-stop. Existing hardware-UART
CLI restrictions still apply; one-shot debug is also usable over the existing
CLI connection. Native USB timed streaming remains unsupported by that transport
gate. A timed stream ending does not disable flight control.

Rows include raw_x/y, bias_x/y, corrected_x/y, deadbanded_x/y, filtered_x/y,
mapped_lateral/longitudinal, mapping flags, both gains/clamps, roll/pitch corrections,
roll_active/pitch_active, roll/pitch inactive reasons, roll_stick_centered and
pitch_stick_centered, base/final angle targets, flow validity/age, IMU validity,
armed state and telemetry snapshot age. Legacy `active` / `reason_inactive`
remain roll aliases.

While DISARMED, independent preview filters calculate `preview_roll_deg` and
`preview_pitch_deg`. These are hypothetical requests using the configured gains,
mapping and clamps. They ignore master enable, sticks, mode, receiver and throttle
for bench observation, but still require calibrated fresh valid flow/IMU and a
fresh heartbeat. `preview_valid=1` means at least one preview axis has completed
startup with nonzero gain/limit; a zero-gain axis stays zero. `preview_reason`
explains unavailable data. Preview is cleared when armed and never enters the
returned offsets, desiredAngle, PIDs or motor outputs.

Applied `roll_correction_deg` and `pitch_correction_deg` remain EXACTLY ZERO while
disarmed; actual `filtered_x/y` are also reset. Use the separate preview fields
to observe hypothetical disarmed commands. With zero gains at boot all requests
are zero. Mapping telemetry still exposes the corrected sensor orientation.

## Disarmed bench procedure (no propellers)

1. Remove propellers, physically isolate motor power, power FC/sensors/receiver
   normally, and keep the aircraft DISARMED throughout. Keep normal stabilized
   attitude estimation running. No arming workaround is needed for V2 preview.
2. Keep `set flow_hold_enable 0`. Place the level camera over a textured surface
   at fixed height and run existing `flow_calibrate_zero`; wait for success.
3. Start with swap/invert all zero and collect a `flow_hold_stream 10` window for
   each direction: RIGHT, LEFT, FORWARD, BACKWARD. Translate the COMPLETE level
   aircraft without tilting it. Observe corrected components and dominant axis;
   raw values should move above/below their calibrated biases, not necessarily
   cross raw zero. Hold still between motions until the LPF settles.
4. If lateral hand motion dominates X, keep swap=0. If it dominates Y and
   forward/back motion dominates X, set swap=1. If neither axis cleanly separates
   the directions, do not enable control: this simple 90-degree/reflection mapping
   cannot fix an arbitrary mounting angle or an unverified sensor signal.
5. Choose the inversion on the sensor axis routed to lateral so RIGHT produces
   mapped_lateral < 0 and LEFT > 0. Choose the inversion on the axis routed to
   longitudinal so FORWARD produces mapped_longitudinal < 0 and BACKWARD > 0.
6. Still disarmed with master OFF, set both gains to a small preview value:

   ```text
   set flow_hold_kp_x 0.01
   set flow_hold_kp_y 0.01
   set flow_hold_max_roll_deg 1
   set flow_hold_max_pitch_deg 1
   flow_hold_stream 10
   ```

   Repeat each translation. After filter startup/settling, expect:

   | Hand motion | Mapped lateral | Mapped longitudinal | Hypothetical request |
   | --- | --- | --- | --- |
   | RIGHT | negative | near zero | preview roll negative: LEFT |
   | LEFT | positive | near zero | preview roll positive: RIGHT |
   | FORWARD | near zero | negative | preview pitch negative: BACKWARD/nose up |
   | BACKWARD | near zero | positive | preview pitch positive: FORWARD/nose down |

   Applied corrections and roll_active/pitch_active must remain zero/false.
   Opposite hand motions should produce opposite preview signs. If they do not,
   resolve orientation/bias/rotation effects before any flight activation.
7. Disconnect the flow data input: preview_valid must become false and preview
   requests zero at timeout. Covering the lens is not a reliable stale-frame test.
8. Restore both gains to zero and keep master off when finished. Use `save` to
   retain verified settings; unsaved changes are lost at reboot.

Under the UNVERIFIED no-swap/no-invert orientation, the target corrected signs
would be RIGHT X<0/Y≈0, LEFT X>0/Y≈0, FORWARD X≈0/Y<0, BACKWARD X≈0/Y>0. These are
the desired convention to test, not a claim that this camera currently emits it.
For other mappings, the source component/sign follows the equations above.

## QUADX motor effects

Verified order: M1/GPIO12 right rear, M2/GPIO13 right front, M3/GPIO21 left rear,
M4/GPIO14 left front. Existing roll coefficients are [-1,-1,+1,+1], pitch
coefficients [+1,-1,+1,-1]. Positive roll lowers the right side; positive pitch
raises the rear/lowers the nose. Arrows describe the corrective contribution with
ordinary positive PID gains and available output headroom, not an unconditional
instantaneous motor value in the presence of other PID terms/saturation.

| Requested correction | M1 / 12 | M2 / 13 | M3 / 21 | M4 / 14 |
| --- | --- | --- | --- | --- |
| LEFT roll (negative) | ↑ | ↑ | ↓ | ↓ |
| RIGHT roll (positive) | ↓ | ↓ | ↑ | ↑ |
| FORWARD pitch (positive) | ↑ | ↓ | ↑ | ↓ |
| BACKWARD pitch (negative) | ↓ | ↑ | ↓ | ↑ |

The new real-controller/mixer tests verify all four directions. The preview
does not actuate these motor contributions while disarmed.

## Files changed

- `lib/Espfc/src/Control/FlowHold.h`: independent axes, mapping, telemetry, isolated preview.
- `lib/Espfc/src/Controller.h` and `Controller.cpp`: two returned angle offsets and pitch stick input.
- `lib/Espfc/src/SerialManager.cpp`: snapshot raw Y and calibrated bias Y.
- `lib/Espfc/src/Cli.h`: runtime parameters and expanded debug row/help.
- `lib/Espfc/src/MotionStream.h`: bounded row capacity increased to 2048 bytes.
- `test/test_flow_hold/test_flow_hold.cpp`: V2 coverage and retained V1 regressions.
- `docs/FLOW-HOLD-V1.md`: link to this superseding guide.
- `docs/FLOW-HOLD-V2.md`: this guide.

The existing CLI exit/reboot/arming-inhibit behavior is unchanged. V2's disarmed
preview solves orientation inspection without enabling an armed bench workaround;
it does not introduce a new flight activation interface. Configuration persistence
was subsequently added through normal `save`; bias still requires calibration
after reboot, independently of a saved enable flag. This now runs automatically
once at stationary startup; see [FLOW-STARTUP-CALIBRATION.md](FLOW-STARTUP-CALIBRATION.md).

## Validation results

- `pio test -c test/imu.ini -e native`: **106/106 passed**, comprising 35 FlowHold
  tests and 71 existing sensor/diagnostic tests. Coverage includes all eight mapping
  combinations, independent overrides even when swapped, signed X/Y and bias,
  independent filter dt/deadband, destination clamps, gates, mapping reset, disarmed
  preview isolation, bounded streaming, real angle PID injection and QUADX signs.
- `pio test -e native`: all 11 suites attempted; generic native compilation still
  fails on existing Windows ArduinoFake Print/String overload ambiguity for
  size_t/unsigned long long in CLI/Logger. This is not an all-suite pass.
- `pio run -e esp32s3`: **successful**, using the user's existing custom 16 MB S3
  board configuration unchanged. Flash 956,901 / 6,553,600 bytes (14.6%); RAM
  84,920 / 327,680 bytes (25.9%). No firmware upload was performed.
- Logs: `.pio/flow-hold-v2-tests.log`, `.pio/flow-hold-v2-all-native.log`,
  `.pio/flow-hold-v2-s3-build.log`. Physical camera orientation and flight response
  are not established by these host tests; use the disarmed procedure above.
