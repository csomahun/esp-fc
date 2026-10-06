# Existing-flight oscillation analysis

Read-only analysis; no firmware/gain changes or flashing. Reproduce with
`python tools/analyze_rate_oscillation.py CSV --start START --end END`.
Times are relative to first CSV row. Windows selected from previously reviewed
initial departures, not an automated flight/impact classifier.

141152 base, 5.1?5.9 s: 448 rows. Dominant positive roll peaks separated by
0.41 s (~2.44 Hz); pitch peaks 0.42 s (~2.38 Hz).
144303 base, 3.2?4.3 s: 616 rows. Pitch positive peaks separated by 0.54 and
0.50 s (~1.85?2 Hz). Only one selected roll peak: no roll frequency estimate.
Short nonstationary windows contain only one/two periods, so these are rough
cycle measurements, not a precise natural frequency or frequency-response model.
Peak selection uses 10 ms means, local 5-bin maxima >15 deg/s and strongest-first
150 ms separation; those choices intentionally suppress small local maxima.

Sum P+I+D+F opposes P on 21.9% roll /37.5% pitch recorded rows in the first
window and11.4%/20.5% in the second. This measures logged-row occupancy and is
not proof that I alone causes the departure. Prior trace gives explicit examples
where I outweighs braking P.

PID-sum vs future gyro correlation over 0?200 ms: first window roll r=.979 at
180 ms, pitch r=.836 at150 ms; second roll .761 and pitch .856 both at200 ms.
Boundary maxima, periodic ambiguity, closed-loop feedback and changing amplitude
prevent interpretation as physical actuator delay. Gyro rate also integrates
angular acceleration; command-to-rate phase is not solely ESC lag. Do not use
these numbers to configure a compensation delay or tune a motor model.

Conclusion: low-frequency growing oscillation remains despite prior bounded
software fixes. Evidence supports investigating integral contribution and total
loop lag, not an established new coding defect. No arbitrary PID retune applied.

Plan:
1. Keep FLOW disabled; preserve verified motor mapping, idle1130 and protocol.
2. Treat the next gain change as an experiment, not a fix: reduce roll/pitch I
   together as one hypothesis while holding P,D,filters and angle gain fixed;
   choose numerical values only with a controlled validation arrangement.
3. Compare onset, rate amplitude growth and motor saturation at matched conditions;
   retain the existing rollI70/pitchI50 as rollback values. Ground/unloaded motor
   tests cannot validate this. Existing CSV replay cannot predict a new closed-loop
   flight trajectory or guarantee a safe gain.
4. User has no test stand or scope. Seek supervised testing with appropriate
   equipment before another uncontrolled flight; repeated unchanged flights add
   risk without resolving actuator identification. No additional timing dumps or
   disassembly requested.

The analyzer was run successfully on both windows. Native/ESP32 builds were not
rerun because this change adds only an offline script and report.
