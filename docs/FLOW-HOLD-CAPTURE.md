# Disarmed FLOW HOLD capture over native USB or hardware UART

Commands:

```
flow_hold_capture 3
flow_hold_capture_status
flow_hold_capture_cancel
```

Duration is whole seconds 1–10. Sampling is 10 Hz into a fixed 100-record buffer
(approximately 7 KB), with no dynamic allocation. A start acknowledgement is
printed before the sampling clock starts. No sample formatting or printing occurs
during recording. Avoid other CLI commands during the measurement; requested
status/cancel responses still print normally.

After the duration expires, stored `FLOWCAP,...` rows print to the SAME CLI
connection that started the capture, followed by `FLOW capture COMPLETE` and the
sample count. Native USB is accepted, as is hardware UART. The existing hardware-
UART-only continuous stream remains unchanged. An active stream must be stopped
before capture; starting a stream during capture/dump is rejected.

The dump sends one bounded row per CLI service visit using the same ordinary
Stream output as `flow_hold_debug`. USB transmission can wait for host buffering
at this point, but sampling has already finished. It is not a real-time USB
stream. Pending CLI input takes priority between rows, so status/cancel remain
usable. Cancel discards samples and stops recording or the remaining dump. Starting
another capture during either recording or dumping is rejected. Ctrl-D cancels.

The command requires DISARMED. Arming during recording or dumping aborts and
discards the data; no subsequent rows are sent. It does not arm/disarm, enable
FLOW HOLD, change gains/mapping, reset calibration, or write motor outputs.

## Row contents and timing

Every row contains timestamp_ms, raw_x/y, bias_x/y, corrected_x/y, filtered_x/y,
mapped_lateral/longitudinal, preview_roll_deg/preview_pitch_deg, flow_valid,
flow_age_ms, flow_hold_swap_xy, flow_hold_invert_x and flow_hold_invert_y.
It also includes snapshot_age_ms and preview_valid.

These are copies of the latest coherent controller telemetry, not a second
controller or estimator. timestamp_ms is the capture time since boot;
snapshot_age_ms exposes how old that telemetry was. flow_age_ms includes that
snapshot age. Stale snapshots (50 ms or older) are marked invalid. flow_valid
also checks the configured flow timeout. Invalid records are retained for
diagnosis rather than silently dropped. Check validity before interpreting preview
values. Capture never changes source telemetry.

The first scheduler visit samples immediately, followed by no more than one
sample per 100 ms. Normal 3-second capture gives 30 samples; 10 seconds gives at
most 100. Scheduler delays can reduce this number; no synthetic catch-up samples
are generated. Actual timestamps show timing. Expiry uses nonblocking, wrap-safe
elapsed-time comparisons.

`filtered_x/y` retain their existing **applied-control** meaning: they are zero
while disarmed. Disarmed hypothetical corrections remain in the independent
`preview_roll_deg` / `preview_pitch_deg` fields. With zero gains, those previews
are also zero, but corrected and mapped components still show orientation. For
nonzero preview requests, use the previously documented small preview gains while
keeping master enable OFF; capture does not change gains automatically.

## Bench procedure

1. Remove propellers and isolate motor power. Power the FC/sensors, keep the craft
   DISARMED, and keep `set flow_hold_enable 0` throughout.
2. Hold the camera stationary and level over a textured surface at fixed height.
   Run `flow_calibrate_zero` and wait for successful completion.
3. Run `flow_hold_capture 3` on the same native USB CLI used by Configurator.
4. During those three seconds, translate the complete level drone only RIGHT,
   without tilting or changing camera height. Wait for the stored rows to finish
   printing and copy them as the RIGHT capture.
5. Return to a suitable starting position, settle, and repeat separate three-second
   captures for LEFT, FORWARD and BACKWARD. Do not combine directions in one run.
6. Compare corrected and mapped components. With correct swap/invert settings:

   | Motion | mapped_lateral | mapped_longitudinal |
   | --- | --- | --- |
   | RIGHT | negative | approximately zero |
   | LEFT | positive | approximately zero |
   | FORWARD | approximately zero | negative |
   | BACKWARD | approximately zero | positive |

   The source raw sign is not necessarily the corrected sign because of bias.
   Opposite movements should produce opposite mapped signs. If axes are swapped
   or signs differ, adjust the runtime mapping while disarmed between captures,
   using [FLOW-HOLD-V2.md](FLOW-HOLD-V2.md). Do not infer orientation from names.
7. If using nonzero preview gains, RIGHT should request negative/left roll, LEFT
   positive/right roll, FORWARD negative/backward pitch and BACKWARD positive/
   forward pitch after filter startup. These are preview values only; actual
   applied offsets remain zero. Restore gains to zero after bench work.

No firmware flashing is performed as part of this implementation.
