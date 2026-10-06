# Control timing fixes

These are authorized runtime fixes following CONTROL_TIMING measurements, not
just diagnostic changes. No gains, axis mapping, motor protocol, sensor register
configuration, FLOW logic, height estimator, or safety thresholds were retuned.
Nothing flashed. Hardware stability has not been established.

## Changes

- Initialize the ISR higher-priority-task-woken flag to pdFALSE.
- Only enqueue a gyro notification when the read produces a new sample and the
  configured loop divider is due. Timer synchronization still executes each tick.
- Drain at most 63 queued notifications, processing the current gyro state once
  and current accelerometer state once. Queue events contain no sample payload;
  replaying old notifications could not reconstruct old samples. Gyro processing
  retains priority. The existing empty-queue safety path remains in place.
- PID I uses elapsed time between accepted filtered gyro read timestamps; D/F
  use its reciprocal. First sample, recovery after a safety rejection, and zero
  or >=25 ms intervals use nominal dt. The normal stale-sensor safety remains
  unchanged. Duplicate samples still skip PID. Rate remains the configured rate
  for configuration purposes; dt is the actual interval used in arithmetic.
- Gyro prefilter uses successful-read intervals. Subsequent gyro and PID filters
  update coefficients using their respective elapsed intervals without resetting
  signal history. Configured frequencies, weights and notch Q remain stored.
  FO/biquad frequencies are limited to 45% of instantaneous sample rate during
  discretization. PT filters use their configured continuous-time cutoff.
  Median/FIR remain sample-count filters. Other sensor/fusion filters are untouched.
- Flash staging grows from 128 to 2048 bytes; ordinary writes require a full
  1024-byte batch instead of flushing a partial buffer every Blackbox iteration.
  Forced sector-boundary/close flushes retain partial bytes. The chunk loop no
  longer issues a zero-length write for exact multiples. Journal begin is deferred
  until data is written. This reduces write frequency; it does NOT make flash
  asynchronous or eliminate flash stalls. Unflushed tail can be lost on power loss.

## Limits and verification

This cannot force an 800 Hz physical delivery rate. Timer notifications can still
coalesce when the sensor task is late; the L3G4200D is polled without a FIFO.
Shared latest-state delivery does not recover overwritten samples. Follow-up
hardware measurements must establish the achieved cadence and remaining jitter.
Neither moving flash writes to another task nor batching alone proves real-time
behavior. A further logger redesign may be needed if measured pauses persist.

Repeat the props-removed CONTROL-TIMING.md procedure. Send build_info, two CLI
snapshots and CONTROL_TIMING BBL/CSV. Check pid_dt_source is
GYRO_SAMPLE_ELAPSED_NOMINAL_FIRST_OR_INVALID. Internal dt now follows sample
read timestamps, while pid_dt_us measures execution scheduling; they need not be
identical each cycle. Check no reused-sample PID executions, fewer rapid duplicate
calls, and improved logging-on cadence. Do not infer hover stability from tests.

Files: src/main.cpp; Espfc.cpp; SensorManager.cpp; Controller.h/.cpp;
Control/Pid.h/.cpp; Filter.h/.cpp; Sensor/GyroSensor.h/.cpp;
Utils/FilterHelper.h/.cpp; Cli.h; Blackbox/BlackboxFlashfs.cpp under
lib/Espfc/src; lib/betaflight/src/platform.h; test/test_flow_hold/test_flow_hold.cpp;
Target/Queue.h; test/test_control_timing/test_control_timing.cpp;
docs/CONTROL-TIMING.md and this document.

Logs: .pio/timing-fix-tests.log and .pio/timing-fix-build.log.
