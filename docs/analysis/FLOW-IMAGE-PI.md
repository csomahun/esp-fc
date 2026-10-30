# Height-independent FLOW_PI (2026-10-30)

## Behavior

New `flow_hold_control_mode FLOW_PI` (numeric 2) uses the existing coherent
FLOW/IMU pipeline and causal gyro integral. DIRECT=0 and VELOCITY_PI=1 retain
existing math and height/airborne eligibility. No sensor wiring, tuning of those
modes, gyro timing limits, yaw trim, ToF policy or motor path is changed.

For corrected sensor counts, subtract the configured roll/pitch/yaw rotational
counts, apply existing invert/swap and positive radians/count scale, then compute:

```
right = -mappedScaledResidualX / frameDt
forward = -mappedScaledResidualY / frameDt
```

These quantities are rad/s image-motion proxies, NOT m/s or geographic angles.
FLOW_PI requires configured enabled rotation compensation (including yaw coverage
when a nonzero yaw coefficient is configured), finite fresh attitude, calibrated
bias, reliable FLOW timing and the existing gyro coverage. Height is observational
only: no multiplication by height, no invented height, no height gain scheduling,
no reset on source change, missing height, ToF timeout or stale ToF alone.
Sensitivity therefore varies with actual height. Restrict experimental operating
height; the mode does not fix incorrect optical scale or rotation compensation.

New accepted samples pass the existing PT1 filter and priming. The existing
FlowVelocityPi anti-windup, bounded integral, duplicate-sequence suppression and
zero activation output are reused. Gain units are degrees/(rad/s) for P and
degrees/rad for I. The max-speed setting is a rad/s outlier bound in FLOW_PI.
The max-roll/pitch settings remain degrees of extra ANGLE command.

## Startup and output separation

From boot, valid samples are processed independently of ARM, ANGLE and throttle.
The existing isolated bench PI also runs in FLOW_PI whenever sensor prerequisites
are valid, regardless of flight gates. `flow_velocity_preview` exposes its P/I and
output. This state is never copied into live integrators or returned to motors.
Live I stays reset while output is denied. No accumulated ground correction is
injected at arming.

Live offsets still require master enable, ARM, ANGLE, healthy receiver/failsafe,
finite fresh attitude, throttle above the existing low-throttle threshold and
valid motion data. Only FLOW_PI bypasses the height-dependent airborne gate;
there is no AUX position request requirement or altitude activation dwell.
This permits engagement during takeoff once throttle and sensor gates allow it;
it is not a physical airborne detector. Pilot override independently disables
and resets the corresponding live axis. Disarm/failsafe/hard IMU faults remain
immediate denials. No mode can command motors while disarmed through this feature.

Position hold is never eligible in FLOW_PI. Its meter-based targets are not fed
into this angular-motion controller. Keep `flow_pos_hold_enable 0` for clarity.

## Missing data

When no new FLOW sample arrives, duplicate controller visits hold the existing
output without integrating again. Existing isolated timing-invalid retention is
extended to FLOW_PI, requires fresh independent IMU/gyro coverage and retains the
accepted sequence and timestamp. Rejected frames do not refresh accepted age.
At age >= min(flow_hold_sample_timeout_ms,120 ms), motion becomes unavailable;
normal live PI reset/zero output applies. Hard invalid data is not promised grace.
Only eligible parser/timing glitches use the existing retention path; nonfinite,
rotation, gyro, calibration and outlier failures are not silently bridged.
Recovery follows the existing trustworthy-boundary/priming rules; no missing
interval is replayed. Long outages are not hidden.

## Configuration and persistence

The existing velocity settings block is reused without altering its layout or
storage schema v16. Gains are mode-specific in meaning but share the existing
`flow_vel_*` storage slots. ENTERING OR LEAVING mode 2 clears both P and I gains
to zero; reselecting the same mode does not. Thus old m/s gains are not installed
as rad/s gains automatically, and switching back also requires explicit gains.
Existing saved DIRECT/VELOCITY_PI configurations migrate unchanged. New firmware
can save/load mode 2 normally; older firmware does not support value 2. Preserve
a dump before rollback. No hardware save is performed by this implementation.

Status `flow_pi_status` aliases `flow_velocity_pi_status`, and identifies FLOW_PI,
rad/s inputs, no required height, shared settings and retention limit. Some legacy
status suffixes and capture field names still contain mps; in FLOW_PI they must
not be interpreted as physical speed. The mode header is authoritative. Existing
mode-76 debug layout is reused: channels 0/1 are rad/s*1000 in FLOW_PI, 2/3 their
negative errors, 4/5 applied degrees*1000, and existing flags/reasons keep their
encoding. Height-valid remains an observation, not an eligibility requirement in
mode 2. Record the selected control mode alongside every log. No new debug mode.

## First prop-off check (no save)

Keep disarmed, remove propellers, hold the sensor level above a textured surface.
These commands intentionally set zero gains first:

```
set flow_hold_control_mode FLOW_PI
set flow_hold_enable 1
set flow_pos_hold_enable 0
set flow_rot_comp_enable 1
set flow_vel_kp_x 0
set flow_vel_ki_x 0
set flow_vel_kp_y 0
set flow_vel_ki_y 0
set flow_vel_max_roll_deg 1
set flow_vel_max_pitch_deg 1
flow_pi_status
flow_velocity_preview
```

Existing calibrated scale and R/P/Y matrix must already be correct. Test known
forward/back and right/left motion, then tilt with minimal sensor translation.
A pure tilt should leave little residual motion; large residual means fix the
measurement/compensation before adding live gains. With props still removed,
nonzero gains can be evaluated in isolated preview. There is no universally safe
flight gain established by this build. Do not automatically copy the old 4/1.
No automatic settings save, upload, arming or motor action is performed.

## Validation

New native cases cover absent height/source changes, angular units independent
of height, no airborne dependency, isolated ground preview versus zero disarmed
output, ANGLE denial, exclusion of position control, duplicate I suppression,
120 ms expiry, timing-retained exact sequence/timestamp across micros wrap,
mandatory rotation compensation, mode validation and gain clearing. Existing
DIRECT, VELOCITY_PI, gyro, ToF, IMU, storage and controller tests run unchanged.

Commands:

```
pio test -c test/all_native.ini -e native
pio run -e esp32s3
git diff --check
```

Logs: `.pio/flow-pi-native.log`, `.pio/flow-pi-build.log`.
Native tests and compilation do not prove hardware stability or cure the observed
pitch oscillation. Physical confirmation is pending.

Final verification: full native suite 501/501 PASS in 15 groups. After the final
mode-2 generic FLOW diagnostic flag adjustment, the FLOW velocity group was
rerun: 134/134 PASS. ESP32-S3 build SUCCESS; static RAM 258792/327680 bytes.
Actual Cli::execute Xtensa frame: 1056 bytes / 1536-byte budget. No new allocation
or persisted block size was introduced. git diff --check PASS. No flash, hardware
save, arming or motors were performed. Existing platformio.ini user edit preserved.
