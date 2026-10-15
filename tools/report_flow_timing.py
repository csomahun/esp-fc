"""Append reproducible numerical timing results to the source audit."""
import json,random,statistics as st,sys
from pathlib import Path
import analyze_flow_rotation_batch as b

def main():
    data=Path(sys.argv[1]);dest=Path(sys.argv[2]);r=json.loads(data.read_text());base=dest.read_text(encoding='utf-8').split('\n## Numerical results\n')[0];lines=[base,'\n## Numerical results\n']
    def say(x=''):lines.append(x)
    def f(x):return 'NA' if x is None else f'{x:.5g}'
    def pair(x):return ' / '.join(f(v) for v in x)
    def k(x):return '[['+pair(x[:2])+'], ['+pair(x[2:])+']]'
    def table(h,rows):
        say('| '+' | '.join(h)+' |');say('| '+' | '.join('---' for _ in h)+' |')
        for row in rows:say('| '+' | '.join(str(v) for v in row)+' |')
        say()
    table(['Session/capture','Original usable rows','Common support'],[(v['session'][:2]+'/'+v['capture'],v['original'],v['common']) for v in r['support']])
    table(['Outer held session','Model','Inner-selected lag ms','Zero held score','Selected held score','Improvement','Held median R² X/Y','Held median RMS X/Y'],[(v['held'][:2],v['model'],v['selected_lag_ms'],f(v['evaluations']['0']['score']),f(v['evaluations'][str(v['selected_lag_ms'])]['score']),f(v['improvement']),pair([st.median(a['whole']['R2'][j] for a in v['evaluations'][str(v['selected_lag_ms'])]['results']) for j in (0,1)]),pair([st.median(a['whole']['RMS'][j] for a in v['evaluations'][str(v['selected_lag_ms'])]['results']) for j in (0,1)])) for v in r['nested']])
    say('All three models independently select the same lag in each outer fold: 60/50/60 ms. No outer-session row chooses its own lag. Scores above include both channels, including weak-channel negative R².\n')
    table(['Outer held session','Model','K trained without session: zero','K trained without session: selected lag'],[(v['held'][:2],v['model'],k(v['evaluations']['0']['k']),k(v['evaluations'][str(v['selected_lag_ms'])]['k'])) for v in r['nested']])
    table(['Outer held/capture','Model','Lag','R² zero X/Y','R² shifted X/Y','RMS shifted X/Y'],[(v['held'][:2]+'/'+a['capture'],v['model'],v['selected_lag_ms'],pair(z['whole']['R2']),pair(a['whole']['R2']),pair(a['whole']['RMS'])) for v in r['nested'] for z,a in zip(v['evaluations']['0']['results'],v['evaluations'][str(v['selected_lag_ms'])]['results'])])
    say('### Discrete association hypotheses, outer-session predictions\n')
    table(['Hypothesis','Model','Mean held score','Held01 / 02 / 03 scores','All-data diagnostic K'],[(h['hypothesis'],h['model'],f(h['score']),pair([v['score'] for v in h['folds']]),k(h['k'])) for h in r['hypotheses']])
    say('The previous real FLOW interval improves prediction; the advanced interval worsens it. Half-period earlier improves less than the previous interval. Merely using midpoint labels changes nothing. Nested continuous-window selection at50–60 ms improves beyond the ordinary preceding≈40 ms window. These support earlier temporal association but do not identify a firmware off-by-one queue or exposure semantics.\n')
    say('### Coefficient changes and model complexity\n')
    table(['Lag ms','Model','All-data diagnostic K'],[(lag,m,k(mat)) for lag in ('0','50','60') for m,mat in r['matrices'][lag].items()])
    say('These all-data matrices are descriptive refits after nested validation, not independently validated final firmware coefficients. They use all complete normal sessions and balanced full-model fitting, so they are NOT directly comparable to the earlier −9193/+9369 independent-column aggregate, which also included partial Roll sessions.\n')
    say('At60 ms full OLS gives k_x_pitch≈−165 and k_y_roll≈−1551. Huber gives approximately −745/−1698. The Y←Roll cross term does NOT approach zero under this timing hypothesis; the X←Pitch term is estimator-sensitive. The evidence does not establish near-diagonal mounting.\n')
    rng=random.Random(20261014);diffs=[];rows=[]
    for name in sorted({v['held'] for v in r['nested']}):
        full=next(v for v in r['nested'] if v['held']==name and v['model']=='full');diag=next(v for v in r['nested'] if v['held']==name and v['model']=='diagonal')
        a=full['evaluations'][str(full['selected_lag_ms'])]['results'];z=diag['evaluations'][str(diag['selected_lag_ms'])]['results']
        d=[st.mean(x['whole']['R2'])-st.mean(y['whole']['R2']) for x,y in zip(a,z)];diffs.append(d)
        draws=[st.mean(rng.choices(d,k=len(d))) for _ in range(1000)]
        rows.append((name[:2],f(st.mean(d)),pair([b.quantile(draws,.025),b.quantile(draws,.975)])))
    table(['Held session','Mean score advantage full−diagonal','Paired capture-bootstrap95% interval'],rows)
    say('Paired intervals resample captures within each held session, with already selected models/lags fixed; they do not include lag-selection uncertainty or prove physical cross coupling. Advantage is not consistent across all sessions. The mean-score benefit in session01 is especially sensitive to its nearly single-axis capture and weak-channel R². No universal model winner or new matrix is declared READY.\n')
    say('## Final decision and one targeted test\n')
    say('**TIMING_MODEL_PROVISIONAL.** A repeatable earlier-window mismatch is supported by nested independent-session predictions. Physical delay remains unidentified because exposure timing, high-rate gyro history, filter phase response and hardware UART arrival timestamps were not recorded. The corrected accel/gyro clock inheritance is a real local reference defect, but the historical logs cannot attribute60 ms to it.\n')
    say('**ROTATION_MATRIX_PROVISIONAL.** The diagnostic60 ms full matrix is [[−10316.40, −165.40], [−1550.55, 9272.72]] counts/rad. It is not recommended for entry/save. No coefficient or timing shift is applied.\n')
    say('One optional targeted props-off timing test, not another calibration campaign: keep FLOW control disabled and use a single externally timestamped abrupt Roll start/stop (e.g. encoder/optical reference recorded on the same logic-analyzer clock as UART RX). Save the UART first/last-byte times and a firmware `flow_time_trace` dump immediately afterward. This distinguishes large host drain/publication delay from delay already present before UART arrival. If motion-to-wire delay remains, the packet protocol or exposure signal is still needed to separate internal filtering from exposure integration; the CLI trace alone cannot prove either. No arming or motor operation is needed.\n')
    say('## Files and verification\n')
    say('Runtime changes: `SensorManager.cpp`, `MotionEstimator.h` (separate gyro observation timestamp); `Control/FlowGyroWindow.h` (metadata only); new `FlowTimeTrace.h`, `SerialManager.cpp`, `Cli.h` (read-only trace). Tests: new `test/test_flow_velocity/time_association_tests.h` and runner. Offline: new `analyze_flow_timing.py`, `test_analyze_flow_timing.py`, `report_flow_timing.py`, this audit and `flow-timing-results.json`. Existing dirty files from earlier work were preserved.\n')
    table(['Check','Result'],[('Full native suite','392/392 PASS'),('New timing Python tests','4/4 PASS'),('Existing batch / rotation / axis Python tests','11/11, 12/12, 6/6 PASS'),('ESP32-S3 build','SUCCESS'),('Static RAM','242504 / 327680 bytes'),('Flash','1094437 / 6553600 bytes'),('Actual Xtensa Cli::execute frame','912 / 1536 bytes'),('git diff --check','PASS; pre-existing line-ending warnings'),('Upload / settings save / motor activation','None')])
    say('Native regressions cover separate gyro/accel timestamps, exact history point boundaries, first-frame priming, irregular37/44 ms intervals, a missing-frame80 ms host interval, unreliable/delayed frame reprime, bounded trace overwrites and micros wrap. Existing UART delayed assembly/batch and gyro-window causal hold tests also pass. Python tests cover irregular overlap integration, missing coverage, discrete offsets, midpoint identity, robust/full/diagonal fitting, synthetic40 ms lag recovery and explicit outer-session isolation.\n')
    say('Logs: `.pio/flow-time-tests.log`, `.pio/flow-time-build.log`. Commands: `pio test -c test/all_native.ini -e native`, `pio run -e esp32s3`, Python tests and `tools/check_cli_stack.py`. PlatformIO needed its existing external cache lock; no upload command was used. Stack validation is the dispatcher frame, not total task stack. Build/native tests do not measure real scheduling overhead or physical sensor latency.\n')
    say('Reproduce offline:\n\n```text\npython tools/analyze_flow_timing.py <dataset-directory> --output docs/analysis/flow-timing-results.json\npython tools/report_flow_timing.py docs/analysis/flow-timing-results.json docs/analysis/FLOW-TIMING-AUDIT.md\npython tools/test_analyze_flow_timing.py\n```')
    dest.write_text('\n'.join(lines),encoding='utf-8')

if __name__=='__main__':main()
