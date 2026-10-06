# October 3 flight-log review

## Scope and interpretation

Read all 87 supplied October 3 CSV files: 313,556 rows, 86 unique file contents.
`111730.BBL.csv` is byte-identical to `113633.BBL.csv`; these are not independent trials.
No firmware, tuning or source recordings changed. Only this report, the JSON
metrics and a host-side analysis script were added.

Firmware headers form two groups: 42 files say Oct 2 17:03:11; 45 say Oct 3
15:49:48. All use revision 0000000, so the banner alone cannot establish an exact
source revision or whether individual settings changed between runs. Debug modes
70/71 demonstrate that timing/authority instrumentation exists in the newer logs.

Mode counts: I2C_HEALTH69=32, FLOW_PITCH63=18, HEIGHT_ESTIMATOR68=2,
FLOW_TIMING70=7, PITCH_AUTHORITY71=28. Custom mappings were checked against source;
early FLOW correction magnitudes may use older scaling, so cross-build numeric
gain comparisons are not made. Low validity bits have the documented meaning.

Metrics use any motor >1100 as a motor-activity proxy, NOT proof of flight or
arming. This includes ground spool-up and potentially post-impact activity.
Percentages are recorded-row occupancy, not independent sensor-frame probabilities.
ANGLE flags are logged AUX selections, not proof all internal safety gates passed.
Initial NaN mode fields are excluded rather than invented. Derived CSV heading
is not used as the firmware attitude; dedicated debug attitude is used instead.
Ground truth position, free-flight/held/props-off labels and impact times are absent.

## 1. ANGLE is absent in several non-hovering records

`Blackbox::updateMode` logs mode selections: ARM bit0, ANGLE bit1, AIRMODE bit20.
1048577 therefore means ARM+AIRMODE without ANGLE; 1048579 includes ANGLE.

Examples with ANGLE absent throughout known-mode motor-active rows:

- `185920.BBL (1).csv`: FLOW pitch active 0%, correction0, despite valid height
  throughout and valid velocity during much of the recording.
- `204329.BBL.csv` and `204329.BBL (1).csv`: velocity, rotation and height valid
  throughout motor-active rows; correction0 and ANGLE selection absent.
- `164056.BBL (10)/(11)/(12).csv`, `182758.BBL (2).csv` also lack ANGLE.

In `160201.BBL (3).csv`, ANGLE is absent about76% of known-mode motor-active
rows; control allowed is about24%, despite reason0 in the timing debug field.
This is strong evidence of mode gating, not a failed optical sensor in that run.

`Controller.cpp::updateOuterLoop` uses attitude feedback only in ANGLE; otherwise
sticks command angular rate. Centered sticks in rate mode do not command level
attitude. `FlowHold.h` explicitly blocks hold with `not_angle`.
AIRMODE does not replace ANGLE and does not enable self-leveling.
Desired-angle diagnostics can be retained/stale in rate mode, so their difference
from measured pitch must not be treated as an active attitude-tracking error there.

## 2. All recordings have a weak configured level response

Every header reports `levelPID=5,0,0`. This is separate from rate pitch26/50/12
and FLOW velocity gains. Blackbox copies the configured level gains directly.
`Control/Pid.h` defines LEVEL_PTERM_SCALE=.1; `Model.h` multiplies levelP by it.
Thus the nominal ANGLE law for this configuration is:

    desired pitch rate [deg/s] = 0.5 * (desired pitch - measured pitch) [deg]

This is before filtering, output limits or any runtime scaling. A10deg error
requests only5deg/s. Under an ideal rate-tracking approximation the outer-loop
time constant is roughly2s, not a prediction of actual vehicle recovery.
The repository fresh-config levelP45 would give4.5/s, nine times this gain;
that fact is not a recommendation to jump immediately to45 on this aircraft.

Recorded example: `160201.BBL (7).csv`, 6.601s from first row:

| Quantity | Value |
|---|---:|
| Desired pitch | -1.10deg |
| Measured pitch | +14.13deg |
| Requested pitch rate | -8deg/s |
| Measured pitch rate | +78deg/s |
| Requested/applied mixer pitch | -0.063 / -0.063 |
| Motors M1/M2/M3/M4 | 1847 / 2000 / 1936 / 1893 |
| Measured yaw rate | +20deg/s |

The approximately15.2deg error produces the expected rounded -8deg/s request.
There is already serious pitch departure here while instantaneous yaw is BELOW
the28.65deg/s FLOW guard. This rules out the yaw cutoff as a universal initiating
explanation. The rate controller is also failing to achieve the requested negative
rate at this instant; weak outer gain alone is not a complete proven crash cause.

## 3. Timing has improved in the newer records

Six of seven FLOW_TIMING files have zero recorded dt mismatch in motor-active rows.
In `160201.BBL (2).csv`, consecutive-sequence final snapshots show166 ACCEPTED and
one FILTER_PRIMING, over observed frame durations28.24..55.61ms. This is consistent
with the timestamp-window fix accommodating real jitter.

Across these seven logs, explicit reason codes observed are0 ACCEPTED,
15 ATTITUDE_OR_YAW,17 FILTER_PRIMING and, in `(5)`,4 FLOW_DT_OUT_OF_RANGE.
No explicit GYRO_TIMING_INVALID or GYRO_INTERVAL_MISMATCH codes appear in these
motor-active portions. `(5)` contains a saturated negative mismatch field, which
cannot be interpreted as an exact -32768us measurement.

Important diagnostic limitation found in source: `MotionEstimator::tick` can set
`controlVelocity.valid=false` for current attitude/yaw/IMU conditions without
updating its numeric rejection enum. Therefore reason0 alone does not establish
current validity; inspect validity/control flags too. Per-sequence summaries use
the last recorded row, and do not establish a perfect native sensor acceptance rate.

## 4. Yaw cutoff contributes, but is not the whole problem

The existing code rejects new FLOW velocity at |yaw rate|>.5rad/s (28.65deg/s), or
|roll|/|pitch|>20deg. Its optical rotation model compensates roll/pitch, not yaw.
Raising the yaw cutoff does not prove that rotating-image FLOW is valid translation.

`210919.BBL.csv` shows last valid incoming velocity around7.495s and last active
pitch correction around7.575s. Around7.6..7.8s the requested yaw rate is about1deg/s
but measured yaw averages48deg/s; by7.8..8.0s it averages65deg/s. Height and rotation
configuration/timing flags remain valid. This strongly matches the yaw guard;
that file lacks an explicit rejection enum to isolate it beyond doubt.
Reason15 in the newer timing files confirms attitude/yaw rejection occurs elsewhere,
but combines both conditions and cannot itself distinguish them.

The unrequested yaw and the loss of FLOW assistance are separate problems.
Existing logs do not identify whether yaw originates in thrust imbalance,
dynamic control response, contact, motor/prop trouble, or another cause.

## 5. QUADX desaturation is usually preserving requested pitch

Across the28 authority logs, requested and applied pitch debug values match in
about99.75% of motor-active rows at logged precision. Some files contain genuine
span scaling near large departures. This is evidence about commanded differential,
not proof of thrust or torque. Motor driver rounding/transport and stopped motors
must still be distinguished from pre-output mixer diagnostics.

`182758.BBL (1).csv`,1.799s:

- Desired pitch -0.20deg; measured +7.42deg.
- Desired pitch rate -4deg/s; measured +38deg/s.
- Requested/applied mixer pitch both -0.100.
- Motors1825,2000,1909,1908: mean front1954, mean rear1867, front advantage87 units.
- Yaw42deg/s.

The front pair is commanded harder and full requested pitch survives despite M2
reaching2000. The aircraft still moves away from the desired pitch at that moment.
Thus further mixer changes alone are not justified by this example. It also does
not prove a hardware fault: rate-controller dynamics and physical test conditions
remain alternative explanations.

## 6. Gyro/I2C shutdowns remain present in newer logs

Nine I2C_HEALTH files contain the gyro-fault flag somewhere in the full recording,
including two from the newer firmware group. Most motor-active samples look fresh
because the safety logic immediately stops motors at the stale threshold; examining
only powered samples would miss the fault.

| File | Fault time from first row | Gyro age | Motor outputs immediately after |
|---|---:|---:|---|
| `165946.BBL (1).csv` | 4.071473s | 25ms | 1000,1000,1000,1000 |
| `165946.BBL (3).csv` | 4.570923s | 26ms | 1000,1000,1000,1000 |

In `(1)`, preceding outputs are1891,2000,1958,1943 and failure count rises75->77.
In `(3)`, preceding failure count242 rises to243 at shutdown.
The safety behaves as designed. An airborne aircraft would fall after this shutdown;
the recordings cannot establish whether failure preceded contact in each trial.
Do not disable the stale-gyro safeguard. FLOW/ANGLE tuning cannot repair a bus fault.
The ultimate electrical/software/device cause still needs per-device transaction
metadata and physical investigation.

## 7. What changed, what remains uncertain, and next actions

Earlier FLOW_PITCH logs have substantial height/rotation invalidity. Example
`122718 (2)` has height valid throughout motor-active rows but rotation only42.7%
and velocity18.0%. Newer FLOW_PITCH logs show near100% rotation and height validity.
The signals support improvement, but modes, settings and physical trajectories
differ, so this is not a controlled before/after experiment. Historical failures
must not all be attributed to the current code.

Priority based on this broader evidence:

1. Confirm ANGLE selection and internal activation for intended hover operation.
   AIRMODE alone is insufficient. Query/inspect mode ranges; no invented AUX channel
   assignments are proposed.
2. Read back `pid_level_p/i/d` and level rate limit. Investigate why levelP is5;
   evaluate basic attitude tracking separately from FLOW tuning. No automatic retune.
3. Resolve recurring stale-gyro/I2C failures before another free-flight trial.
4. Split yaw versus tilt rejection and make a validated yaw threshold configurable;
   fix the tick-rejection diagnostic inconsistency too. These are proposed follow-up
   changes, not implemented in this analysis.
5. Validate FLOW estimates in controlled yaw motion before increasing the guard.
   Then tune FLOW only after the aircraft reliably tracks desired attitude.

Read-only CLI evidence to collect:

```text
build_info
get pid_level_
get flow_hold_
get flow_vel_
get flow_rot_
flow_hold_debug
flow_velocity_debug
flow_timing_status
i2c_health
```

No exact replacement PID gains are proven by these logs. Do not simultaneously
raise FLOW gains, angle limits and yaw threshold; that would obscure which change
helps and could admit false velocity. The files lack actual displacement/height
ground truth, so they cannot quantify hover position error or prove a20cm altitude.

`165946.BBL.csv` has nearly stationary gyro even during substantial commanded yaw
and changing motor outputs. It may be a props-off/restrained test; without the
operator's label it is not evidence of an airborne motor-response failure.
Post-impact extreme rates in other files similarly do not establish the initiating
fault. Operator confirmation of bench/held/free-flight recordings remains useful.

## Reproduction

```text
python tools/review_oct03_logs.py C:/Users/CSOMA-TLAPTOP/Downloads --output docs/flight-log-review-20261003.json
```

The JSON contains a per-file SHA256, firmware header, mode, sample counts,
mode-selection statistics and appropriate per-mode metrics. Source CSVs are read
unchanged. No firmware build/test/flash was necessary for this analysis-only task.
