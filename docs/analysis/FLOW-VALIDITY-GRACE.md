# FLOW last-valid input retention (2026-10-16)

## Behavior change

Previously a finite IMU publication with valid=false immediately replaced the
accepted IMU, invalidated velocity, and forced subsequent filter priming and
controller activation dwell. A rejected ToF sample immediately invalidated the
height source and discarded ToF filter priming. Brief input glitches therefore
caused much longer interruptions than their duration.

FLOW now keeps its accepted finite IMU snapshot on a soft invalid publication.
Eligibility uses that snapshot only while its original timestamp age is strictly
less than 50000 us. Rejected publications do not advance this timestamp, insert
history, integrate acceleration, or generate a new velocity correction. The next
valid publication resumes the existing prediction path. A fresh publication must
still pass every existing finite/quaternion/freshness check.

Nonfinite accel/gyro/Euler/quaternion, invalid quaternion magnitude, future
timestamps, and timestamps preceding the last accepted snapshot fail immediately;
they cannot enter grace. These checks also run on duplicate sequences so a hard
failure cannot hide behind the sequence guard. A hard failure disqualifies the
stored snapshot until a new valid publication arrives. Explicit estimator reset
also discards retention. No good snapshot means no grace. At exactly 50000 us,
normal estimator/controller invalidation applies, including ordinary PI/filter
reset and subsequent dwell as required by existing gates.

The ToF update uses the same retainImu eligibility policy and a local last-valid
snapshot of the existing IMU mailbox, independently of FLOW consumer scheduling.
The original IMU timestamp is used for tilt freshness. A busy mailbox can reuse
that snapshot within the same bound. No new cross-core mailbox or waits are added.
Freshness time is read after each mailbox copy to avoid treating a concurrently
published snapshot as future-dated. Both consumers can observe different latest publications because their mailbox
visits are independent; neither creates a new attitude timestamp.

Rejected ToF status/range/measurement-timeout/bus results now retain the last
accepted filtered height, velocity, filter priming and accepted measurement time
while that time is strictly less than 150000 us old. Raw timestamp, sequence,
distance, range status, sample flags, invalid count, error and rejection reason
still record the current failure. Rejected measurements never update the height
or velocity filters. Their arrival never renews the accepted measurement time.
On recovery, the filter dt is measured from the previous accepted measurement,
not from the intervening rejected raw sample.

At exactly 150000 us from the last accepted ToF measurement, fresh() is false,
the retained source is unavailable, and normal source/estimator/controller gates
apply. AUTO may use its existing barometer fallback; required ToF never falls
back. Disabled/uninitialized sensors, invalid configuration, invalid IMU/tilt,
and excessive tilt fail immediately rather than starting grace. A latched bus
failure remains latched and visible; retention does not retry/reinitialize it.
Rejected physical samples are not hidden even when height remains eligible.

TofState.valid continues to describe the raw-current acceptance result. fresh()
now describes control availability, including retained height. controlTimestampUs()
returns the accepted measurement timestamp. Both source selection and the FLOW
ToF airborne gate use this original time, so they cannot extend the 150 ms bound.
AltitudeHold does not process a rejected raw sequence as a new height update.

The established direct gyro producer, gyro history, causal integration, K matrix,
scale, gyro gap/tail bounds, min/max and activation heights, yaw trim, gains and
stored configuration formats are unchanged. A retained sample cannot override
another independent gate: gyro coverage, actual stale attitude, tilt/yaw limits,
source changes, pilot input, receiver state, calibration, configuration revision,
FLOW timing and velocity freshness still apply. In particular, finite continuous
Blackbox signals alone do not establish eligibility outside these bounds.

## Existing diagnostics (no new mode)

flow_gyro_coverage_status appends imu_retained, imu_grace_uses, and
imu_grace_expirations. Grace uses counts prediction visits with rejected publications for which the
accepted snapshot was reused. Repeated invalid snapshots count per visit; valid
duplicate sequences remain skipped. A soft-invalid publication is evaluated even
when the accel sequence is unchanged. invalid_imu_updates
also counts these rejected publications. Expiration counts a retained episode
that reaches the freshness bound, once per episode; a hard failure is not itself
counted as a freshness expiration.

tof_height_diag_status appends controller_height_data (live_current,
retained_last_valid, other_source, unavailable), last_valid_tof_age_us, tof_grace_uses,
tof_grace_expirations, tof_imu_retained, tof_imu_grace_uses and
tof_imu_grace_expirations. ToF grace uses counts rejected measurements/update
failures retaining height; ToF IMU grace uses counts update visits reusing attitude
(including busy mailbox reads). These are event counters, not elapsed durations
or a count of distinct sensor conversions. The original raw rejection diagnostics
remain available alongside a valid selected height. Existing diagnostic-only
selected-age flags keep their prior meanings; eligibility uses the explicit
150 ms ToF and 50 ms IMU limits above. Snapshot age remains separately checked.

## Validation

Run `pio test -c test/all_native.ini -e native` and `pio run -e esp32s3`.
Logs: `.pio/validity-grace-native.log`, `.pio/validity-grace-build.log`.

Tests cover retained IMU at 49999 us and expiry at 50000 us; repeated glitches and
recovery; same-sequence nonfinite and timestamp regression rejection; ToF raw
8190/status rejection without filter mutation; accepted-sample dt on recovery;
ToF availability at 149999 us and expiry at 150000 us. The integrated direct-gyro
producer/estimator/ToF-selector/FlowHold test starts a VELOCITY_PI session with a
nonzero activation dwell, survives isolated IMU and ToF glitches with exactly one
activation and zero deactivations, then verifies controller deactivation at the
IMU freshness bound. Existing gyro, DIRECT, calibration, storage and PI suites
remain part of the full run. A historical calibration fixture was moved forward
in time because it previously restarted sample timestamps before the preceding
stream ended; that now correctly qualifies as timestamp corruption.

Hardware validation remains pending. After separately installing the reviewed
build, retain the existing configuration, wait for calibration, and collect
flow_gyro_coverage_status, tof_height_diag_status and flow_active_gate_status as
a baseline. Repeat the established powered test with the existing Blackbox mode.
A short raw rejection should remain visible while selected height stays constant
and its accepted age grows; PI should remain active with no extra activation.
Repeated invalid samples must not renew accepted age. Check that real gaps reaching
50/150 ms still deactivate their respective gates. Compare counter deltas and
powered-segment events, not lifetime maxima alone. No flight improvement is claimed
from native tests. No hardware flashing, settings save or motor action is part
of this implementation.

## Final verification results

| Check | Result |
| --- | --- |
| Full native suite | 451/451 passed, 15 groups |
| ESP32-S3 build | SUCCESS |
| Static RAM | 256728 / 327680 bytes |
| Flash | 1128989 / 6553600 bytes |
| git diff --check | PASS |
| Flash / settings save / motor actions | None |

The integrated session asserts unchanged roll and pitch PI reset counters across
both glitches, as well as exactly one activation and no deactivations before
intentional expiry. IMU tests also cover invalid and recovered publications sharing
an accel sequence, future timestamps, no prior snapshot, and freshness across
micros wrap. The ToF test verifies the accepted timestamp remains identifiable
after expiry and that soft range rejection cannot revive a hard-invalid episode.
