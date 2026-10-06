# 205642 mode and rate comparison

Read-only analysis of the seven `BTFL_BLACKBOX_LOG_20261004_205642.BBL*.csv`
exports from the user's Downloads directory. No firmware/settings changes.
The BBL binary was not independently decoded. All exports report debug_mode=72,
rollPID=35,70,12,12,1; pitchPID=26,50,12,12,1; yawPID=40,70,0,0,1;
levelPID=10,0,0. The old banner date does not identify the exact installed source.

Times below are seconds from each CSV's first numeric row, not synchronized video
times or established liftoff times. Ignore the initial nonfinite mode row.
Mode flags describe selection; FLOW_ROLL bit5 provides actual ANGLE status,
bit6 AIRMODE selection (not its throttle latch). Motor output is a command, not
measured thrust or RPM. Large end-of-record peaks may include impact/handling.

## Mode comparison

| Export | Rows / duration | Selected modes while armed |
|---|---|---|
| base | 6730 / 11.63 s | Several early changes; ANGLE + AIRMODE throughout 8–10 s |
| (1) | 3328 / 5.74 s | ANGLE; AIRMODE selected briefly near start, off during 3–5 s |
| (2) | 3416 / 6.04 s | AIRMODE only |
| (3) | 13293 / 22.96 s | Neither ANGLE nor AIRMODE |
| (4) | 2606 / 4.48 s | Neither |
| (5) | 3114 / 5.36 s | Neither initially, then AIRMODE only |
| (6) | 2368 / 4.18 s | Neither; substantial pilot rate requests later |

All finite failsafePhase values are 0 and rxSignalReceived values are 1 in these
exports. The earlier CLI receiver failsafe is not demonstrated in these records.
FLOW roll correction is exactly zero throughout (2)..(6). In (1), it is zero during
the main departure; nonzero correction occurs earlier. The base has active FLOW
roll correction during departure. FLOW_ROLL does not log the pitch correction;
do not reconstruct it from a missing field. With ANGLE absent, the source gates
both FLOW attitude injections off.

## First sustained rate-tracking departures

Heuristic: while armed and rcCommand[3]>1400, absolute gyro minus setpoint error
exceeds 40 deg/s continuously for at least 100 ms. This is a consistent comparison
criterion, not proof of first physical motion. A blank means this criterion was
not reached, not that the axis never moved.

| Export | Roll | Pitch | Yaw |
|---|---:|---:|---:|
| base | 9.499 | 9.212 | 10.304 |
| (1) | 3.486 | 3.333 | 3.865 |
| (2) | 3.501 | 3.342 | 3.789 |
| (3) | 21.502 | 3.137 | — |
| (4) | 2.602 | 2.523 | — |
| (5) | 3.492 | 3.398 | 3.801 |
| (6) | 2.535 | 2.672 | — |

Pitch meets this criterion first in six of seven recordings; (6) is roll first.
Thus a primary yaw-only or ANGLE-only explanation is not supported.

Examples from early oscillation, before relying on terminal peaks:

- AIRMODE-only (2), 3.342 s: requested pitch=0, measured=+43 deg/s,
  P=-36, I=-17, D=+1. Rear-pair mean minus front-pair mean command=-43.5.
  At 3.441 s, gyro=+79, P=-66, I=-99, D=+3; differential=-139.
  These commands oppose positive pitch under the audited QUADX convention.
  By 3.541 s gyro=-23, P=+19 but I=-146 and D=+7; differential remains -101.5.
  I-term outweighs the newly opposing P-term after rate reversal.
- Neither mode (3), 3.137 s: requested pitch=0, gyro=-55,
  P=+46, I=-87, D=+11; differential=-26.5. At 3.236 s gyro=-76,
  P=+63, I=+3, D=-5; differential=+54. At 3.336 s gyro=+93,
  P=-77, I=-19, D=-5; differential=-88. A real logged rate oscillation exists
  even in the user-described better mode, with zero rate request.
- ANGLE-only (1), 3.434 s: pitch request=-7, gyro=+80,
  P=-72, I=-83, D=0; differential=-132. FLOW roll correction=0.

Differential is `(M1+M3-M2-M4)/2`, in logged analog command units, not physical
microseconds of ONESHOT125 pulses. These signs show software correction requests,
not proof that motor thrust followed them.

## Interpretation and next scope

The user's impression of easier initial takeoff without ANGLE/AIRMODE is compatible
with these data, but those modes do not remove all oscillation. Trials differ in
throttle, pilot input and duration, so this is not a controlled mode-only A/B test.

ANGLE adds attitude-to-rate control. AIRMODE is not another leveling mode. In this
working tree, the special ordinary-QUADX collective/scaling branch runs regardless
of AIRMODE; its generic AIRMODE mixer branch is an `else if`. AIRMODE still affects
low-throttle I-term resetting (`Controller::resetIterm`). Its selected state is
not automatically its active throttle-latched state.

The common rate-control/motor-response loop remains the useful investigation
target. I-term dominance around reversal is observed, but does not by itself prove
a coding defect, justify disabling I, or identify physical actuator delay. Retain
the current motor order; no evidence here supports another remap. Rate mode does
not provide automatic leveling or horizontal position hold, so translation alone
there is not evidence of a mapping failure.

Before further flight/tuning, replace the previously reported melted/repaired
propeller if it is still installed and secure the movable battery/ESP assembly.
Then assess the common rate loop before tuning ANGLE or FLOW. No arbitrary gains
or additional control changes were applied from this comparison.
