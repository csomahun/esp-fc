# Control timing diagnostics

Diagnostic-only CONTROL_TIMING = 73, appended after FLOW_ROLL = 72. Storage
schema stays 7. The original instrumentation was diagnostic-only. See CONTROL-TIMING-FIX.md for the subsequent authorized timing changes.
Counters start at boot; status is read-only and does not reset them.

`control_timing_status` reads a coherent nonblocking mailbox. A busy mailbox may
skip a publication; snapshot_age_us exposes old snapshots. All accumulators have
one writer, the control task (gyro filter, controller, motor apply).

Measurement points:
- loop_dt_us: entry-to-entry Controller::update, including duplicate-sample and
  safety exits. This is NOT the sensor/main task polling loop.
- fresh_gyro_dt_us: completion-to-completion of NEW filtered gyro publications.
  This is software arrival, not physical ADC sampling time. Samples overwritten
  before filtering are not counted as filtered samples.
- pid_dt_us: start-to-start of controller passes that reach the outer/inner PID
  path after the unchanged safety and duplicate checks. Not execution duration.
- motor_update_dt_us: completion-to-completion of motor driver apply calls,
  including unchanged/disarmed commands. NOT timer pulse repetition or motor RPM.

PID dt now follows elapsed filtered-sample read timestamps after the first pass.
The first/invalid interval uses the configured nominal interval. CLI reports the
internal dt from the last executed pass; execution interval and sample interval
are distinct measurements. See CONTROL-TIMING-FIX.md. No new gyro normally means PID is skipped, NOT run
with reused data. total_pid_updates_without_fresh_gyro measures that separately.
`gyro_reused_this_cycle` means no NEW filtered publication since previous
controller call, including before the first sample; it does not imply PID ran.

First events prime clocks, not zero-length intervals. Interval counts, 64-bit
sums/counters, min/max/average are since boot; unsigned timestamp subtraction
handles micros rollover provided event gaps are less than one full wrap (~71 min).
Latest dt is retained when an event does not happen. Inspect flags and event
counts rather than interpreting retained dt as a new event.

Blackbox fields, microseconds saturated to signed 32767:

| Field | Meaning |
|---|---|
| debug[0] | latest controller interval |
| debug[1] | latest fresh filtered gyro arrival interval |
| debug[2] | latest actual PID pass interval |
| debug[3] | latest software motor apply interval |
| debug[4] | flags below |
| debug[5] | current consecutive controller calls without fresh gyro |
| debug[6] | maximum consecutive controller calls without fresh gyro |
| debug[7] | total controller calls modulo 32768 |

Flags: bit0 fresh gyro this controller iteration, bit1 no fresh gyro, bit2 PID
executed, bits3/4/5/6 loop/gyro/PID/motor interval has at least one measurement.
Fields are read on the control task after mixer apply when it runs, sharing the
latest controller iteration. They are last-event intervals, not fabricated
simultaneous sensor arrivals. Blackbox downsampling can miss individual cycles;
CLI cumulative counters retain those events. No serial printing in flight loops.

## Props-removed collection

After installing the built firmware yourself, remove all props and keep FLOW
 disabled. Run:

```text
build_info
set debug_mode = CONTROL_TIMING
save
```

After reboot wait for startup calibration. Run `control_timing_status`, wait
10 seconds, run it again; send both complete outputs and build_info. CLI may
alter workload, so also collect a short Blackbox recording outside CLI: arm
with props removed, remain at low throttle for about 10 seconds, then disarm.
Do not use this step for a loaded motor test. Send original BBL and decoded CSV,
not only screenshots. Do not change PID gains, protocol or filters for this test.

## Electrical capture

Probe yellow relative to black at each controller. Record supply voltage,
probe attenuation, sample rate/timebase, channel identity and exact commanded
motor value. Use DC coupling. Capture voltage high/low, high pulse width,
rising-edge period, min/max and mean of widths/periods over many pulses,
missing/extra pulses, and edge ringing if visible. Repeat identical command
values on all four channels, stepping upward then downward through a modest
props-removed range, stopping for unexpected behavior. Use the existing motor
test interface to hold a command; an armed attitude controller will vary outputs
and cannot be treated as a fixed-command source. No high-speed test is needed.

Source expectation for current ONESHOT125 is command 1000 -> 125 us,
1500 -> 187.5 us, 2000 -> 250 us; these endpoints describe encoding, not a request
to run unloaded motors at maximum. Async 2000 Hz nominal period is 500 us.
Measure these; this does NOT prove proprietary controller compatibility.
A hardware timer can repeat unchanged pulses faster than PID changes commands.

For response delay, capture command transition and independent optical RPM
signal on a common timebase. Report delay to first RPM change and settling,
separately for increases/decreases. Command waveform alone cannot measure motor
response. Do not assume the unused blue LED wire is RPM telemetry.

The supplied OTHER-architecture screenshot reads 2.400 ms period, 41.6% duty,
2.79 V high: inferred high width about 0.9984 ms and frequency about 416.7 Hz.
That is not the current nominal 125-250 us encoding. It cannot establish what
these controllers require unless its provenance is tied to these controllers.

## Files

New Control/ControlTiming.h and test/test_control_timing/test_control_timing.cpp.
Hooks: Sensor/GyroSensor.cpp, Controller.cpp, Output/Mixer.cpp.
Runtime ownership/mailbox: Model.h. CLI: Cli.h. Blackbox: Blackbox/Blackbox.cpp,
ModelConfig.h and lib/betaflight/src/platform.h enum additions.
Actual-controller regression: test/test_flow_hold/test_flow_hold.cpp.
All paths above are under lib/Espfc/src unless otherwise stated.

Verification logs: .pio/control-timing-tests.log and .pio/control-timing-build.log.
