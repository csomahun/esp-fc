# FLOW startup zero calibration

The velocity extension retains this startup state machine and adds status fields; see [FLOW-VELOCITY-HOLD.md](FLOW-VELOCITY-HOLD.md).

Each boot clears calibration validity and biases, waits 1.5 seconds from serial
startup, then automatically collects 100 valid fresh isolated FLOW samples.
At 25 Hz collection takes about 4 seconds. Keep the complete aircraft stationary
on the ground throughout startup. All collection is nonblocking.

The existing manual and automatic paths now share these criteria:
- 100 finite X/Y samples, from unique valid FLOW frames with reliable isolated
  timing and age below 250 ms. Batched/unreliable samples are excluded.
- Welford means give bias_x/y; population standard deviations give stddev_x/y.
- Both standard deviations must be finite. Optional `flow_zero_max_stddev`
  rejects excessive spread when positive; its default 0 disables spread rejection.
  The 100-count boundary now only labels valid calibrations GOOD versus NOISY.
  See [reliability report](FLOW-RELIABILITY-AUTHORITY.md) for quality diagnostics.
- Each attempt has an 8-second deadline. Invalid samples are skipped and counted;
  insufficient usable samples give timeout or timeout_invalid_samples.
- Excessive spread gives sample_spread; nonfinite statistics fail separately.

Failures keep calibration invalid, wait 1 second, and retry until the first
success. Automatic attempts wait while armed and abort if armed during an
automatic attempt. They do not modify arming behavior. The first success latches
startup completion for the boot: motion, capture, flight and diagnostic resets
never restart automatic calibration. FLOW HOLD is gated off while calibration
is invalid or collecting. Normal existing gates still apply after success.

`flow_calibrate_zero` explicitly starts a new attempt and invalidates previous
calibration immediately. A manual success also satisfies startup calibration.
After startup has succeeded, a later failed manual attempt stays invalid until
the user requests another manual attempt; it does not reactivate startup retry.
`flow_zero_reset` likewise does not clear the once-per-boot completion latch.

`flow_calibration_status` reports validity, progress, biases, stddevs, collected
and rejected counts, startup phase, current reason and last result. Automatic
startup emits no continuous CLI output. Numeric old biases may remain visible
as diagnostic values after a failed manual attempt, but are invalid and unused.

Bias, validity and startup state are runtime-only. FLOW HOLD settings retain
the normal EEPROM persistence (now version 3 for the velocity settings). No PID/mixer/motor/receiver
behavior was changed. Fresh config still defaults to flow_hold_enable=0.

Bench: boot stationary; poll flow_calibration_status until valid=1 and
startup_phase=done; move the craft and capture diagnostics; confirm biases and
sample count remain fixed. Reboot stationary and confirm a new calibration.
