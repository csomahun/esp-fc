# Common roll/pitch/yaw control and motor-command audit

Completed 2026-10-05 using the seven 20261004_205642 CSV exports and the current
working-tree source. This is a software command-path audit, not an ESC response
measurement. No firmware, gains or aircraft settings were changed or flashed.

## Source trace

`Controller::update` accepts a new filtered gyro sequence, checks sensor health,
and supplies elapsed sample time to all three inner PIDs. First/invalid intervals
use the nominal interval. `outerLoop` builds desired rates; ANGLE additionally
uses roll/pitch attitude error. FLOW adds roll/pitch attitude offsets only where
ANGLE injection is active. `innerLoop` uses the same `Pid::update` implementation
on roll, pitch and yaw, then multiplies the clamped result by TPA.

In `Control/Pid.cpp`: P follows setpoint minus gyro (with P filtering); I integrates
the relaxed error times dt; D uses negative measured-rate derivative; F uses the
setpoint derivative. The summed output is clamped to +/-0.66 by the configuration
in `Model::begin`. Stored I has a separate limit. Saturation permits unwinding
existing I but blocks growth/crossing zero. The saturation flag is global across
axes and comes from the previous mixer update, not per-axis measured actuator
authority. This is a limitation, not proof that it caused the recorded departure.

TPA in this source multiplies the whole returned PID output, including I/F, even
though the Blackbox compatibility header advertises a PD TPA mode. Blackbox logs
the individual PID terms *before* output clipping and TPA. Do not demand numerical
equality between the logged P+I+D+F and motor differential without accounting for
these transformations. This audit does not change that established behavior.

Ordinary QUADX maps motor destinations directly to configured output channels.
Yaw is sign-adjusted by yawReverse before mixing. Collective shifting and uniform
axis scaling can reduce authority without changing motor indexes. In the current
QUADX branch these operations are not enabled exclusively by AIRMODE. AIRMODE
still changes low-throttle I reset behavior and is gated by its throttle latch.

`Mixer::writeOutput` maps [-1,+1] to configured analog motor range 1130..2000.
The ESP32 driver stores each channel command and generates the analog waveform.
With asynchronous ONESHOT125, software writes and physical pulse generation are
different events. Neither the software apply timestamp nor Blackbox motor[] is
an RPM measurement. The proprietary motor controllers' interpretation and dynamic
thrust response cannot be verified from these exports.

## Logged command-path check

Tool: `tools/audit_rate_motor_chain.py`; full results: `rate-motor-205642.json`.
Assumptions: ordinary QUADX, analog motor range 1130..2000, yawReverse=0, as reported
by the user. The inverse mixer recovers roll/pitch/yaw components from all four
motor commands and restores raw PID yaw convention. A common collective cancels.

Only finite armed rows in the explicitly selected early windows are included.
The windows are relative to the first CSV row, not synchronized liftoff/impact.
Rows with |PID sum|<10 logged units or |recovered axis command|<0.01 are excluded
from sign comparison to avoid zero/quantization ambiguity. Fractions are per
recorded row, not time-weighted and not percentages of all flight time.

| Export | Window (s) | PID-to-motor sign agreement, roll / pitch / yaw | At least one motor at maximum, rows |
|---|---|---|---|
| base | 8.7–9.8 | 100% / 100% / 100% | 13.6% |
| (1) | 3.0–4.0 | 100% / 100% / 100% | 15.7% |
| (2) | 3.0–4.0 | 100% / 100% / 100% | 16.0% |
| (3) | 2.7–3.7 | 100% / 100% / 100% | 0% |
| (4) | 2.2–3.2 | 100% / 100% / 100% | 51.6% |
| (5) | 3.0–4.0 | 100% / 100% / 100% | 15.3% |
| (6) | 2.2–2.8 | 100% / 100% / 100% | 47.2% |

These figures show no sign inversion introduced between PID sum and motor commands
in the compared rows. They do not prove equal amplitudes, zero latency, correct
physical motor rotation, or that every unexamined row behaves identically.
Touching the motor ceiling does not alone prove that requested torque was lost:
collective shifting may retain the differential. The lower motor limit, PID clamp
and axis scaling are separate constraints.

With neither ANGLE nor AIRMODE in export (3), the selected pitch rate error RMS is
56.0 deg/s and no motor reaches maximum. The common-loop oscillation therefore
cannot be explained solely by ANGLE, FLOW, or upper motor-command saturation.
In that window PID sum opposes P on 20.3% of the rows with |P|>=10. This is an
observation, not a requirement that sum must always have P's sign: integral trim
and derivative damping can legitimately oppose instantaneous P.

The earlier point samples establish integral dominance around some reversals:
export (2), 3.541 s, P=+19, I=-146, D=+7, with pitch rate=-23 deg/s and request=0.
The motor differential follows the resulting negative sum, not a different sign
introduced by the mixer. No new code defect is established by this alone.

## What can be done next

1. Keep the verified motor mapping. Replace the damaged/melted propeller and fix
   the battery/ESP assembly if those known mechanical issues remain. Otherwise
   repeated tuning trials confound the physical plant with controller behavior.
2. Verify the common rate loop before tuning ANGLE or FLOW. Separate initial
   departure from impact, match a video to its log, and compare like throttle/
   operating conditions. Current records are not a controlled A/B experiment.
3. Electrical command verification requires measuring the command input relative
   to its ground. Physical response delay additionally requires synchronized RPM
   or thrust measurement. A single oscilloscope trace of the yellow wire cannot
   supply mechanical delay. A propeller-free RPM measurement can assess unloaded
   starting/response, but does not validate loaded flight response. Do not infer
   exact ESC delay from closed-loop PID/gyro correlation.
4. Until that measurement is available, describe the issue as common-loop
   oscillation with possible tuning/actuator/mechanical contributions. Do not
   disable integral action or choose new gains solely from the sign percentages.
   A controlled tuning procedure needs sound hardware and a safe test setup;
   this report does not request another uncontrolled indoor takeoff.

Example rerun from the repository root:

```powershell
python tools/audit_rate_motor_chain.py 'C:\Users\CSOMA-TLAPTOP\Downloads\BTFL_BLACKBOX_LOG_20261004_205642.BBL (2).csv' --start 3 --end 4
python -m unittest discover -s test/host -p test_rate_motor_chain.py
```

Verification: three Python unit tests passed, covering inverse QUADX with both yaw
directions and shifted collective, equal motors, and invalid normalization range.
All seven selected log windows processed successfully. Native firmware tests and
S3 build were not rerun because no firmware or build configuration changed.
