# Static yaw trim - audit (2026-10-15)

## Pre-change audit (recorded before implementation)

1. Input.cpp normalizes RC and applies RcDeadband. Controller::outerLoop uses
   calculateSetpointRate(YAW,input); that function reverses yaw input then calls
   Rates. Yaw remains rate-controlled in ANGLE mode. Trim must not touch this.
2. Control/Pid.cpp::update computes P/I/D/F from desiredRate and gyro (rad/s),
   clamps their sum to +/-oLimit; Controller::innerLoop multiplies by TPA and
   writes state.output[YAW]. Model initializes oLimit=0.66, iLimit=itermLimit*0.01.
   Target defaults override itermLimit to 10, hence +/-0.10 internally, logged
   as +/-100. These limits will not be changed.
3. No firmware axisSum array exists in this path. Blackbox::updateData exports
   individual P/I/D/F *1000. CSV axisSum[2] is a derived sum, before PID clipping
   and TPA, not the exact final mixer request. In the supplied 154426 CSV all
   3993 rows have axisSum[2] exactly equal to P+I+D+F.
4. Output/Mixer.cpp::updateMixer reads state.output[YAW], multiplies by
   (yawReverse ? +1 : -1), then each Mixers.h yaw coefficient. QUADX order is
   RR,FR,RL,FL; yaw coefficients are [-1,+1,+1,-1]. Thus with default
   yawReverse=0, negative PID-domain yaw decreases RR/FL, increases FR/RL.
   Positive reverses these changes; yawReverse=1 reverses both. QUADX_1234 order
   is FL,FR,RR,RL, with coefficients [-1,+1,-1,+1]. Physical CW/CCW requires
   actual motor/prop direction and wiring; code alone does not establish it.
5. The internal mixer/PID unit is a normalized float, not degrees, RC units or
   microseconds. Motor normalized range is [-1,+1]. Blackbox scales by 1000.
6. The trim insertion will be after PID clipping/TPA, before yawReverse and
   motor distribution. Existing PID limits stay in place. Select +/-0.10 as a
   conservative trim bound: 15.15% of the existing 0.66 PID output limit, and
   equal to the target default I limit. It is a design bound, not new authority.
7. Built-in all-motor quads use allocateMotors: scale correction span only if
   too large, then shift collective into the allowed interval. The legacy path
   retains airmode scaling/shift and limitOutput. writeOutput finally clamps
   [-1,+1], maps to configured min/max, and honors _stop (disarm/motor-stop).
   setOutputSaturated supplies existing PID anti-windup; trim must share it.
8. ModelConfig is append-only, schema13, 2048-byte EEPROM with a four-byte header.
   ConfigStorage exact-size migration, Model::preSave/postLoad and the existing
   save backend are used. New schema14 will append one float, legacy default 0.
9. CLI params supply set/get. save commits the whole config; reboot is separate.
   New trim setting will reject active/requested ARM, nonfinite/out-of-range
   input. yaw_trim_status will be read-only and disarmed, using a mixer snapshot.
10. Existing Blackbox axisP/I/D/F and motor[0..3] remain unchanged. Motors originate
    from final state.outputUs (with existing digital encoding). Add YAW_TRIM at
    the end of both debug enums and CLI names, leaving FLOW_HOLD selectable.

Planned diagnostics: actual PID mixer input, configured trim, armed requested
sum, yaw P/I/D, rate setpoint/measurement, motor commands and limiter flags.
For built-in all-motor quads, project the final clamped normalized motor vector
onto its yaw signs, returning the equivalent PID-domain command. This is a
command decomposition before PWM rounding, not measured physical torque.
Other mixer geometries report UNKNOWN explicitly. Snapshot publication uses the
existing nonblocking mailbox; no text or storage writes in the control loop.

No settings will be applied and no hardware will be flashed.

## Implemented behavior

Insertion: `Output/Mixer.cpp::updateMixer`, immediately before assigning
MIXER_SOURCE_YAW. `requestedYaw = state.output[YAW] + yawStaticTrim` only while
armed and the configured trim is finite/in range. Zero trim takes the original
PID value without even an addition (including signed zero). Invalid runtime
trim is ignored and flagged. Disarmed mixing receives the original PID value;
writeOutput's unchanged stop logic still supplies the configured disarmed values.
Motor-stop and the existing failsafe disarm path remain effective.

The sum proceeds through yawReverse, existing mixer rules, collective allocation,
airmode and final limiting. No extra PID clamp is inserted after trim. Available
motor authority remains the same; requesting more can consume headroom and trigger
the existing anti-windup behavior. Trim never writes RC, setpoint, gyro or PID
integrator state. This does not promise sufficient yaw authority at every throttle.

With `mixer_yaw_reverse=0` and no saturation:

| Internal trim | RR | FR | RL | FL |
| --- | --- | --- | --- | --- |
| -0.040 | decreases | increases | increases | decreases |
| +0.040 | increases | decreases | decreases | increases |

These are commanded motor changes, not a claim about clockwise physical yaw.
The same physical corners apply to QUADX_1234 with its different channel order.
Enabling yaw reverse reverses these changes. Tests exercise both geometries and
both reverse states using the production mixer.

## Configuration and CLI

Schema14 appends one float `yawStaticTrim`, default0, exposed as `yaw_static_trim`.
Schema13 and earlier load zero without interpreting absent bytes. The saved FLOW
bias block and all previous prefixes remain intact. Load/postLoad sanitize NaN,
infinity and out-of-range values to zero. Storage still uses the same 2048-byte
EEPROM allocation, exact version-size checks and ordinary Model save/load.

The following is an example for manual use; it was NOT executed on hardware:

```text
get yaw_static_trim
set yaw_static_trim -0.040
get yaw_static_trim
yaw_trim_status
set debug_mode YAW_TRIM
save
reboot
```

Setting trim requires disarmed state and ARM switch off. Accepted values are
**-0.10 through +0.10**, in normalized internal PID/mixer units. `set` changes
configuration RAM; subsequent armed mixing uses that value. `save` is needed for
persistence; reboot is separate. Reset with `set yaw_static_trim 0` and `save`.
There is no automatic estimation, in-flight adaptation or automatic saving.

`yaw_trim_status` is read-only, disarmed/ARM-off only. It reports current config
and the last successfully published mixer snapshot separately, its age, actual
PID output after clamp/TPA, requested yaw, I term, setpoint/gyro in rad/s, four
final outputUs motor commands and flags. This is the latest snapshot, not a
retained flight record; after disarm it normally describes disarmed outputs.
The nonblocking existing mailbox prevents torn cross-task snapshots.

For built-in all-motor quads, applied yaw is the projection of final normalized,
clamped motor commands onto the known yaw vector, converted back to PID sign.
It includes desaturation and clipping but precedes PWM rounding. When stopped,
the controller's applied yaw is zero. This is neither a measured torque nor a
reconstruction of physical motor RPM. Non-quad or servo geometries report UNKNOWN.

## Blackbox

`YAW_TRIM` is appended to both existing debug enums and the CLI debug-name table.
All old debug numbers and fields are preserved, including FLOW_HOLD. The existing
Blackbox debug copy path records the new eight fields; ordinary axisP/I/D/F and
motor fields remain untouched. Data originates in the same mixer snapshot.

| Field | Meaning |
| --- | --- |
| debug[0] | configured trim *1000 |
| debug[1] | yaw P *1000, before TPA |
| debug[2] | yaw I *1000, before TPA |
| debug[3] | yaw D *1000, before TPA |
| debug[4] | actual PID mixer input *1000, after PID clamp and TPA, includes F |
| debug[5] | requested yaw including armed trim *1000 |
| debug[6] | applied normalized quad yaw *1000; -32768 means UNKNOWN |
| debug[7] | flags below |

Values use the existing rounded/saturating int16 allocationDebug convention.
Flags: 1 armed, 2 stopped, 4 priority quad allocator, 8 existing saturation flag,
16 collective changed, 32 lower-bound contact, 64 upper-bound contact,
128 applied projection known, 256 snapshot sampled, 512 invalid trim ignored,
1024 normalized output clipping. The saturation flag deliberately retains the
existing allocator/legacy semantics; it is not a new anti-windup policy. Inspect
the requested/applied difference and clipping flags together. P+I+D may differ
from debug[4] because of feedforward, clipping and TPA (the supplied CSV has a
10% TPA header). Existing CSV axisSum does not acquire the static trim.

## First manual test value

**-0.040**, not -40, is a conservative first candidate in the discovered units.
It is equivalent to -40 on the Blackbox PID scale, below the supplied typical
-45..-110 compensating sums and 40% of the observed 0.10 I-limit magnitude.
The suggested -40..-60 logged-unit range corresponds to -0.040..-0.060 internally;
start at its smaller magnitude. Code and tests establish that this has the same
motor-direction effect as the already observed negative PID compensation.
This is a test candidate, not a fitted or flight-validated correction.

First verify zero versus -0.040 motor-pair direction with props removed and the
actual mixer/yawReverse configuration. Use YAW_TRIM for a subsequent controlled
short test to compare I demand, requested/applied yaw and limiting. Return to zero
if the compensation direction or response is wrong. Nothing is applied or saved
by this implementation task; the shipped default remains zero.

## Files and verification

Runtime: `Output/YawTrim.h`, `Output/Mixer.cpp`, `ModelConfig.h`, `Model.h`,
`Storage.h`, `Cli.h`, and the matching debug enum in `lib/betaflight/src/platform.h`.
Tests: `yaw_trim_tests.h`, FLOW hold runner, native Queue adapter source selection;
existing storage tests now expect schema14 instead of13. Existing dirty changes
from earlier work were preserved.

| Check | Result |
| --- | --- |
| Full native regression coverage | 407/407 PASS across full run and final targeted rerun |
| FLOW/mixer group, including six new yaw tests | 111/111 PASS |
| Other 14 native groups | 296/296 PASS |
| ESP32-S3 release build | SUCCESS |
| Static RAM | 245016 / 327680 bytes |
| Flash | 1101729 / 6553600 bytes |
| Xtensa Cli::execute frame | 928 / 1536 bytes |
| git diff --check | PASS, existing line-ending warnings |
| Upload / hardware settings / motor operation | None |

Tests cover exact zero-trim float/mixer equivalence, both signs/reverse/order,
pilot PID addition, unchanged RC/setpoint/gyro/I, allocator equivalence to the
same combined PID request, clipping at reduced/full motor limits, saturation
feedback, disarm/motor-stop and actual Model::disarm(FAILSAFE), save/power-cycle,
legacy migration (including preservation of v13 FLOW bias), bad input and corrupt
out-of-range configuration, and debug/snapshot encoding with UNKNOWN geometry.

The first native run found a test fixture calling disarm without its required
reason. The corrected fixture also required linking the existing native Queue.cpp
adapter. After those test-harness fixes, the targeted group passed all111 tests;
the other296 had already passed in the full run. No failing test remains. The
native Queue adapter intentionally does not emulate RTOS event delivery. Stack
measurement covers the dispatcher frame, not the entire task stack. Hardware
scheduling overhead and flight performance are not measured by these checks.

Commands: `pio test -c test/all_native.ini -e native`, then the corrected
`pio test -c test/all_native.ini -e native -f test_flow_hold`; `pio run -e esp32s3`;
`tools/check_cli_stack.py` on the actual ELF; `git diff --check`.
Logs: `.pio/yaw-static-trim-tests.log`, `.pio/yaw-static-trim-retest.log`,
`.pio/yaw-static-trim-build.log`.
