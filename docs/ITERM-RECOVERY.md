# I-term audit and saturation recovery

Confirmed defect in Control/Pid.cpp: mixer saturation previously froze the
entire I update and its setpoint relaxation filter. An opposing rate error could
not unwind stored I until the saturation flag cleared.

Fix: continue updating the relaxation filter, compute the usual relaxed integral
increment, and while saturated permit only movement toward zero. Clamp at zero
so a large step cannot build opposite-sign integral. Same-sign accumulation and
accumulation from zero remain blocked. Unsaturated accumulation, I limits,
relaxation mode selection, gains, dt and all motor settings are unchanged.
This is conservative recovery using the existing global saturation flag, not
per-axis actuator-aware anti-windup. Relaxation may still reduce the unwind step
according to the configured mode.

Audit: Controller resets inner/outer I when disarmed, and at low throttle with
lowThrottleZeroIterm enabled unless AIRMODE is active. Sensor safety rejection
also clears I. Those paths are unchanged. Reset runs before the normal PID
update, so a disarmed cycle can contain one new integration step, but cannot
accumulate across cycles. AIRMODE intentionally permits accumulation at low
throttle; time spent on the ground can therefore build bias. There is no reliable
landed-state evidence here to justify changing that behavior automatically.

The 141152 onset samples already show oscillation before motor maximum. This
recovery fix is not established as the cause or cure of that onset. Do not infer
excessive I gain solely from an instantaneous I term opposing P; integral bias
and actuator lag can produce this. Logged motor commands are not thrust/RPM.

No gains changed, no firmware flashed. Keep FLOW disabled and idle 1130.
Further onset investigation should separate rate tuning from actuator lag;
replaying recorded gyro can check arithmetic but cannot predict a changed tune's
closed-loop flight response. Do not repeat uncontrolled flights to validate this
recovery-only change.

Validation logs: .pio/iterm-recovery-tests.log and .pio/iterm-recovery-build.log.
