# Attitude tracking review: October 4 flight logs

Read-only investigation of 131749 CSV recordings. User confirms props-on flight.
The initial investigation was read-only. The user subsequently explicitly approved
the bounded timing fix below; it is now implemented. No tuning was changed.

## Early departure evidence

Base recording, seconds from first row:

| Time | Pitch requested dps | Pitch measured dps | P | I | D | Motors |
|---|---:|---:|---:|---:|---:|---|
| 2.60 | 1 | 11 | -8 | 26 | -1 | 1711 1704 1726 1703 |
| 2.80 | -4 | 68 | -60 | -53 | -3 | 1641 1810 1741 1771 |
| 2.90 | -7 | -21 | 12 | -104 | 1 | 1710 1851 1772 1785 |
| 3.00 | -2 | -97 | 79 | -30 | -2 | 1825 1844 1832 1732 |

Rate response reverses while requests are small. These onset samples are not
clipped at maximum. Integral can temporarily outweigh proportional correction
at reversal (2.90 s), but that alone does not prove integral gain is wrong.
Ground contact time and physical thrust are not recorded. Do not derive an
unvalidated PID tune from these samples.

## Source-confirmed remaining timing defect

Fusion::begin sets Mahony/Madgwick sample rate from accelTimer.rate (nominal
400 Hz). Their begin methods only set invSampleFreq; update uses that fixed
interval to integrate gyro and feedback. Fusion::update has freshness checks
but no measured-dt adjustment or duplicate accelerometer sequence gate.
Sensor event delivery may be delayed/coalesced. Therefore nominal AHRS time can
differ from elapsed time even after the PID/gyro filter timing fix. This is a
source defect, not proof that it solely caused the observed departures. Existing
CONTROL_TIMING records neither fusion intervals nor actual firmware attitude.
A numerically correct rate-PID response cannot prove attitude integration is correct.

## Implemented bounded fix

For MAHONY and MADGWICK only:
1. Record last accepted accelerometer sequence and acquisition timestamp.
2. Skip repeated sequence events; use unsigned elapsed sample time on new data.
3. Update AHRS timestep without resetting quaternion or integral history.
4. Explicitly handle first sample, clock wrap, zero time and stale-gap recovery.
5. Preserve gains, axis mapping, motor protocol, receiver, safety thresholds,
   FLOW configuration and other experimental fusion modes.

Validation: actual Fusion integration under alternating 3/7 ms samples should
integrate constant 1 rad/s gyro to approximately 1 rad over 1 second, rather than
0.5 rad using fixed 2.5 ms steps. Repeat calls for one sequence must not advance
attitude. Add nominal-rate, rollover and stale-recovery cases; test both AHRS
implementations. Run full native suite and ESP32-S3 build. No flashing.

The initial automatic approval rejection was resolved by the user's explicit
approval. Fusion.cpp/Fusion.h now apply the change. First samples, zero intervals
and gaps of 25 ms or more use the nominal accelTimer interval. A stale gyro or
accelerometer rejection unprimes the timing clock; the next new sample uses the
nominal interval, and subsequent samples resume measured timing. Duplicate
sequences remain rejected after a stale check. Unsigned subtraction handles
microsecond-clock rollover. AHRS begin changes only timestep, preserving history.

The tests in test_accel_lsm303dlhc exercise both real AHRS implementations with
uneven timing, nominal timing, rollover, duplicate calls, long gaps, stale gyro
recovery and zero elapsed time, plus existing stationary tilt convergence tests.
Logs: `.pio/attitude-timing-tests.log`, `.pio/attitude-timing-build.log`.

No firmware flashed. CONTROL_TIMING still measures controller/PID/output timing,
not fusion timing. This change does not establish that the hardware can hover;
it also does not recover unobserved angular motion during a sensor outage.

After installing the build, with props removed, run `build_info` and verify the
new build identity. Check that the configurator attitude follows slow roll/pitch
movements and returns to level. Send the build_info output and report any lag,
wrong direction or failure to return to level. Keep the current gains and motor
settings for this comparison. Flight validation remains a separate step.

Verification completed: 372/372 native tests passed. ESP32-S3 build SUCCESS; RAM 257224/327680 bytes, flash 1064069/6553600 bytes. Nothing flashed.
