# QUADX collective allocation

With mixer_attitude_priority=1 (the default), the built-in QUADX and QUADX_1234
all-motor mixers prioritize axis
correction over collective thrust. This applies with AIRMODE on or off, in
ANGLE or rate mode. Other geometries/custom mixers keep their existing allocation.
Disarm and MOTOR_STOP still override calculated outputs in writeOutput().
No motor mapping, sensor alignment, receiver settings, PID gains, or motor protocol changes are included. Nothing was flashed.

## Algorithm

Roll and pitch mixer sources retain their existing 1.25 and 1.15 multipliers.
Yaw coefficients/reversal and throttle scaling remain unchanged.

For axis-only corrections c[i], compute their actual minimum and maximum.
The allowed interval is L=-1, U=1, except that a valid mixer_output_limit below
100 changes U to 2*limit/100-1. Thus the allocator respects the actual output cap.

1. span = max(c)-min(c).
2. If span > U-L, multiply all corrections by (U-L)/span.
3. Clamp requested collective to [L-min(c), U-max(c)].
4. Add the resulting collective equally to every motor.
5. Retain final output limiting and normal PWM conversion as a backstop.

Requested collective here is after the existing throttle limit. Attitude-priority
allocation may raise it even at low throttle and with AIRMODE off. This is an
intentional behavior change: a throttle limit is not an absolute motor cap;
mixer_output_limit remains the motor cap.

The shift is final collective minus requested collective. If no shift is needed,
the requested collective is unchanged. Asymmetric combined-axis extrema are
handled without assuming that the correction minimum equals minus its maximum.

With endpoints 1130..1920, PWM = round(1525+395*normalized_output). For example,
an unclipped request of [2120,1450] can shift by -200 microseconds to [1920,1250],
preserving the requested 670-microsecond differential. If the requested span
exceeds 790 microseconds, collective shifting alone cannot preserve it.

## Saturation and anti-windup

For the supported quad allocation, outputSaturated means correction scaling was
necessary, not merely that collective shifting landed on a motor endpoint.
Both upper and lower endpoint contacts are separately reported in debug flags.
The existing Model API distributes the boolean to all inner and outer PIDs.
Their existing integral freeze operates on the previous completed mixer result;
integration resumes once a subsequent allocation preserves the correction span.
This is global anti-windup, not per-axis directional unwinding. The separate PID
sum and I-term limits are unchanged. Other mixer geometries retain legacy behavior.

## D-term inspection

Pid::update uses:

    D = filtered(Kd * dScale * (previousMeasurement - measurement) * rate)

It is a negative measurement derivative, not an error derivative. It opposes
angular acceleration and has no setpoint derivative kick. At constant gyro rate,
raw D is zero; rate-error P also provides braking as actual rate overtakes the
requested recovery rate. D alone is not proportional damping against angular
velocity. Stationary tilt gives zero raw D after filter transients settle.

No D implementation or gains were changed. The current fixed configured PID
timestep is also unchanged. D passes through the notch and two configured D
filters; gyro filtering occurs before differentiation. These add phase delay.
Two static 128 Hz PT1 filters alone have a low-frequency delay of approximately
2/(2*pi*128)=2.5 ms. Dynamic D filtering can replace the first cutoff (defaults
60..145 Hz), and gyro filtering adds delay. Saved filter settings and measured
loop timing are needed to judge the actual flight delay; the defaults alone do
not establish that delay is insignificant or that it caused the instability.

## Blackbox

Append-only MOTOR_ALLOCATION is mode 69 in this current rollback branch, after
HEIGHT_ESTIMATOR (68). Existing mode numbers and standard Blackbox fields are
unchanged. CLI selects it by name:

    set debug_mode MOTOR_ALLOCATION
    save

Run these only after installing the built firmware yourself. This implementation
did not upload firmware or apply aircraft settings.

| Field | Meaning | Scale |
|---|---|---|
| debug[0] | Requested collective after throttle limiting | normalized x1000 |
| debug[1] | Final collective | normalized x1000 |
| debug[2] | Requested correction span, before scaling | normalized x1000 |
| debug[3] | Correction scale; 1000 means unchanged | x1000 |
| debug[4] | Collective shift, final minus requested | normalized x1000 |
| debug[5] | Lower output bound | normalized x1000 |
| debug[6] | Upper output bound, including motor limit | normalized x1000 |
| debug[7] | Flags below | integer bitmask |

Flags: bit0 quad allocation applied; bit1 lost authority/saturation; bit2
collective shift only (no lost authority); bit3 lower endpoint contact; bit4
upper endpoint contact; bit5 armed; bit6 new quad allocator active. Bits 0 and 6
are both clear on the legacy path, including unsupported geometries. On the legacy
path debug[2] and debug[3] are zero and INVALID (not a scale of zero); debug[0],
[1], [4], [5], [6] remain meaningful. Bit2 is reserved for new-allocator shift-only
behavior and remains clear in legacy mode. Bit1 in legacy mode is the OLD
>=0.98 endpoint saturation condition, not a new-allocator authority-loss metric. Values are saturated int16; NaN/Inf
encode as zero. This is software command telemetry, not measured thrust or RPM.
It describes calculated allocation even when disarmed; motor[] reflects the
writeOutput override. Standard gyro, setpoint, PID terms, and motor[] should be
examined alongside these fields. Blackbox can sample the most recent allocation;
do not assume that every logged PID term and mixer snapshot came from the same
iteration when their scheduling differs.

For the next secured rig test, retain the same gains and motor endpoints so this
allocation change can be evaluated on its own. First verify disarmed motor[] stays
at the disarmed command with props removed. Record MOTOR_ALLOCATION during the
rig test and send the BBL plus CSV and active settings. When only collective
shifting is needed, debug[3] remains 1000, bit1 stays clear, and debug[4] changes.
When the requested span exceeds available range, debug[3] drops below 1000 and
bit1 sets. A motor pair at 1920 may remain there while the opposite pair decreases
as requested correction grows. This does not establish free-flight stability.

## Verification

Production-mixer tests cover neutral, pure roll/pitch/yaw geometry, upper/lower
collective shifts, excessive spans, asymmetric combined corrections, motor output
limits, endpoint sweeps with AIRMODE on/off, disarm override, integral freeze and
recovery. A PID test checks measurement-derivative sign and absence of target kick.
Logs: .pio/motor-allocation-tests.log and .pio/motor-allocation-build.log.

Result: complete native suite 327/327 passed (11 new test cases). ESP32-S3 build
SUCCESS: RAM 199432/327680 bytes, flash 1028705/6553600 bytes. No upload performed.

## A/B switch (schema 9)

The runtime CLI boolean mixer_attitude_priority defaults to 1 and is stored by
existing EEPROM save/load. Schema 9 appends four bytes after the complete schema 8
prefix. Exact known schemas 1..8 still load; the new setting defaults to 1 on
migration. Schema 8 yaw deadband and all previous settings remain intact.
The setting is read each mixer iteration; save persists it through reboot.

New allocator:

```text
set mixer_attitude_priority 1
set debug_mode MOTOR_ALLOCATION
save
```

Legacy allocator:

```text
set mixer_attitude_priority 0
set debug_mode MOTOR_ALLOCATION
save
```

Read back after reboot:

```text
get mixer_attitude_priority
```

OFF bypasses allocateMotors entirely and executes the existing legacy AIRMODE
block, verified against Mixer.cpp in commit b10b428. With AIRMODE off, collective
is unchanged and final motor commands clip independently. With AIRMODE on, the
old half-range normalization/throttle clamp applies. The original >=0.98 global
anti-windup threshold is restored too. OFF does not mean that collective can never
be reduced: legacy AIRMODE can reduce it. Current roll=1.25 and pitch=1.15 source
scales are identical in both modes. The MotorAllocation.h algorithm is unchanged.

For A/B comparison, do not change PID, mixer scaling, endpoints, mode switches,
rig or battery between tests. Match battery charge/voltage as closely as possible
and keep AIRMODE selection identical. Compare rcCommand throttle, requested/final
collective, shift, valid correction scale (ON only), motor[0..3], roll/pitch angles
and PID terms. Check debug[7] bit6 to confirm the actual path in each log.

Tests cover production CLI parameter update/readback and EEPROM round trips for
both values, v8 migration, invalid EEPROM byte, existing ON vectors, OFF legacy
reference sweeps with AIRMODE on/off and reduced motor limits, full-throttle
behavior, both QUADX motor orders, disarm and MOTOR_STOP in both switch positions.
The CLI host harness extracts the production Param implementation and parameter
binding, adapting only the output Stream type for the host; it does not emulate the complete serial CLI transport.

A/B verification: 332/332 native tests passed (5 added test cases). ESP32-S3
build SUCCESS; RAM 199448/327680 bytes, flash 1028821/6553600 bytes. Nothing
flashed. Logs: .pio/motor-allocation-ab-tests.log and
.pio/motor-allocation-ab-build.log.
