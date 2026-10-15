# Historical batch analysis: frozen design before examining final holdout.

Reserved final holdout: primary/03_normal_best_axis_examples_112829.txt (entire
session). Excluded from threshold distributions, model fitting, uncertainty,
latency selection and cross-validation training. It is evaluated only after the
method below is fixed. No changes may be justified by its eventual results.

Rows: existing calibrated/finite/timing/gyro-coverage/dt/20-degree attitude gates.
Segmented rows: complete intervals wholly within labelled Roll/Pitch windows;
settle failure alone does not invalidate prior Roll data. Context changes do.
Correction: raw minus each row's recorded bias, validated against session PASS.
Stationary: both accepted-window increment RMS values below .002 rad/frame;
never coefficient training. Data and printed summaries remain auditable.

Axis selection, independent of optical outputs: |primary increment| >= .002 rad
(existing minimum excitation scale), |secondary| <= .2 |primary| (at least 5:1
kinematic dominance). At least 10 selected rows per capture/axis for coefficient
estimation; fewer rows remain reported. Sensitivity: ratios .1/.2/.3 and increment
floors .001/.002/.004; no selection based on holdout or maximum training R2.
Column fit: through-origin OLS, both optical channels. Huber IRLS (1.345 robust
sigma, MAD scale, max 30 iterations) reported separately. Equal capture weight
within session and equal session weight for each column's aggregate; compare
ordinary all-row 2x2 OLS as a distinctly row-weighted diagnostic.

CV: remove entire capture or session, refit from remaining eligible training.
Report whole-capture plus dominant-subset prediction metrics. Uncertainty:
resample sessions then captures within sessions, deterministic seed, 400 draws;
report empirical 2.5/97.5 percentiles, not IID-row confidence intervals.
Latency: -80..+80 ms in 10 ms steps, timestamp-based interpolation of observed
integrated-gyro/dt average rates at interval centers, then multiply by original
dt. Exclude missing interpolation/large gaps and fit-boundary crossings. This is
an approximate diagnostic, NOT reconstruction of the missing high-rate gyro trace.
Evaluate common lag across all sessions, not per-axis cherry-picked lags. Report
zero-lag and best common lag, with common support and CV; never install lag.

Readiness requires evidence across independent sessions, stable coefficients and
signs, OLS/robust agreement, and independent predictions. Weak cross terms or
unstable transfer prevent a final recommendation. Poor R2 alone cannot separate
unmeasured translation, optics and model error. No flight claim or auto-application.
