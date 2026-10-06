# ESP32-S3 motor-output audit

Path: Mixer::writeOutput -> EscDriverEsp32::write -> per-channel command ->
RMT tx-end callback -> transmitOne -> writeAnalogCommand -> transmitCommand.
ONESHOT125 async mode makes apply() a no-op. CONTROL_TIMING motor_update_dt is
therefore software command publication timing, not pulse timing.

Configured 2000 Hz means 500 us of programmed RMT high+low duration, plus ISR
restart latency. Channels start independently and are not phase synchronized.
Every channel uses identical conversion. With divider 4 and the driver's 80 MHz
clock calculation, one tick is 50 ns. 1000 -> 2500 ticks /125 us; 1130 -> 2825
ticks /141.25 us; 1500 ->3750 ticks /187.5 us; 2000 ->5000 ticks /250 us.
Frame total is10000 ticks; current configuration does not overflow 15-bit halves
or request negative low time. Increasing commands increases high duration.
No conversion or motor mapping defect was established for this configuration.
These are source-derived expected values, not electrical measurements.

Confirmed concurrency defect: plain int32_t pulse was written by the control task
and read by the RMT callback without synchronization. Replaced with atomic int32_t
and relaxed loads/stores; no other data is published through this value.
Compile-time ATOMIC_INT_LOCK_FREE check excludes a locking ISR implementation.
Aligned scalar hardware access may already have behaved correctly; this defect
is not proven to explain the flight failure. Per-channel atomicity does not make
all four commands one simultaneous transaction or synchronize pulse phases.

Limits: independent callback restart can add jitter; native tests use a host ESC
stub and cannot verify the RMT electrical waveform. Driver initialization return
codes are not comprehensively propagated. Other protocol/rate combinations may
exceed RMT duration limits; this audit does not certify them. No speculative
protocol, scheduling, gain or motor direction change was made.

Plan: use this build for props-off startup/stop regression only; keep FLOW off,
idle1130, existing protocol and gains. Do not interpret a successful build as a
hover fix. Physical command timing and motor response remain unmeasured. If no
measurement equipment is available, further flight-tuning changes remain
experimental; logs cannot identify proprietary ESC dynamics uniquely. Do not
repeat uncontrolled flight to test this concurrency-only change.

Validation logs: .pio/motor-output-audit-tests.log and
.pio/motor-output-audit-build.log. No firmware flashed.

ESP32-S3 build SUCCESS, source_id=e1766df0b3862013. Native suite completed successfully; host tests do not exercise the ESP32 RMT ISR.
