# 141152 airborne rate-control trace

User confirms base recording was airborne at 5?6 seconds. Times below are
relative to the first exported row, nearest recorded sample to each time.
Source: BTFL_BLACKBOX_LOG_20261004_141152.BBL.csv. Debug mode 72; FLOW offset
zero; ANGLE active. PID terms are Blackbox units, not pulse widths or torque.

| Time s | Pitch request deg/s | Pitch measured deg/s | P | I | D | Sum P+I+D+F | Mean rear minus front motor command |
|---|---:|---:|---:|---:|---:|---:|---:|
| 5.20 | 0 | 39 | -33 | 23 | -8 | -18 | -16 |
| 5.30 | -8 | 86 | -78 | -70 | 2 | -146 | -126.5 |
| 5.40 | -9 | -44 | 29 | -88 | 0 | -59 | -51 |
| 5.50 | 0 | -111 | 92 | 17 | -2 | 107 | 92.5 |
| 5.60 | 5 | 56 | -43 | 72 | -6 | 23 | 20 |
| 5.70 | -12 | 241 | -210 | -126 | -14 | -350 | -298.5 |

Rear-minus-front = (M1+M3-M2-M4)/2 using confirmed physical motor mapping.
The motor differential follows the summed PID sign, including reversals where
stored integral outweighs proportional braking. Similar roll example at 5.70 s:
request +10, measured +56, P=-51, I=208, D=-20, F=0 => sum +137.
Left-minus-right motor mean = (M3+M4-M1-M2)/2 = +117.5.
No motor reaches 2000 in these selected 5.2?5.7 s rows. This does not prove
physical thrust headroom or exclude brief clipping between selected rows.

Source trace: Control/Pid.cpp error=setpoint-measurement; I integrates error;
D differentiates negative measurement. Output/Mixers.h QUADX uses roll
[-,-,+,+], pitch [+,-,+,-], yaw [-,+,+,-]. Output/Mixer.cpp applies common
collective shift and, when necessary, span scaling. Thus recorded motor
commands are consistent with the software mixer signs, not evidence of an
obvious command sign reversal. This does not measure thrust or ESC latency.

Finding: growing oscillatory rate response and significant integral carryover
at rate reversal, on both roll and pitch. Integral involvement is observed;
excessive I gain as the root cause is a hypothesis, not proven. Motor lag,
filter lag and actuator response can also produce this pattern. An instantaneous
PID output opposing P alone is not automatically a software bug.

Separate source concern: outputSaturated freezes the entire I update, including
unwinding. It could impair later saturation recovery, but does not explain the
selected onset rows without evidence of saturation. Do not bundle a speculative
anti-windup rewrite with tuning changes.

Plan: preserve FLOW off, idle 1130 and verified mapping. First evaluate the
rate-loop I accumulation/reset and saturation handling with regression tests
and logged replay. Replay can validate controller arithmetic, not predict flight
with a new tune because the aircraft response would change. Then choose one
bounded change (I tuning if no implementation defect is found), keeping motor
protocol, filters and outer angle gain fixed for comparison. Do not choose a
numerical tune or claim a hardware fix from these CSVs alone. Prefer a properly
secured test fixture to another uncontrolled free-flight trial. No firmware or
settings changed by this analysis.
