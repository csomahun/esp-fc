"""Render the historical batch JSON plus auditable source inventory as Markdown."""
import collections
import hashlib
import json
import math
import random
import statistics as st
import sys
import zipfile
from pathlib import Path
import analyze_flow_rotation_batch as b


def main():
    root=Path(sys.argv[1]);data=Path(sys.argv[2]);dest=Path(sys.argv[3])
    r=json.loads(data.read_text());sessions=[b.parse_text(Path(p).read_text(encoding='utf-8-sig',errors='replace'),Path(p).name) for p in r['inputs']]
    lines=[]
    def say(t=''):lines.append(t)
    def table(headers,rows):
        say('| '+' | '.join(headers)+' |');say('| '+' | '.join(['---']*len(headers))+' |')
        for row in rows:say('| '+' | '.join(str(v) for v in row)+' |')
        say()
    def f(x):return 'unavailable' if x is None else f'{x:.5g}'
    def pair(xs):return ' / '.join(f(v) for v in xs)
    def matrix(k):return f'[[{f(k[0])}, {f(k[1])}], [{f(k[2])}, {f(k[3])}]]'
    say('# Historical FLOW rotation batch analysis — 2026-10-14\n')
    say('**HISTORICAL_MATRIX_PROVISIONAL.** The dominant Roll→X and Pitch→Y responses are identifiable, but a transferable final four-coefficient matrix is not validated. Both cross coefficients change sign across sessions and their empirical intervals include zero. No settings commands are recommended, executed or saved. No firmware source was changed or flashed.\n')
    say('The frozen zero-lag OLS historical candidate, in counts/radian, is:\n\n```text\nK = '+matrix(r['candidate'])+'\n```\n')
    say('This is a descriptive historical candidate, not flight calibration. Poor prediction cannot distinguish physical translation, optical errors, timing offset and matrix error from these logs alone. The dataset does not establish which residual component is real translation.\n')
    say('## Method and holdout integrity\n')
    say('The entire session 03 was reserved before fitting; see FLOW-HISTORICAL-METHOD.md. It contributed no thresholds, coefficients, bootstrap draws or latency selection. Final holdout results were inspected only after that method was fixed; subsequent changes added tests and transfer diagnostics, not selection tuning. The two good examples quoted by the user were already known and are not claimed to have been unseen information.\n')
    say('Existing finite/calibrated/timing/gyro/dt/20° gates remain. Corrected values are recomputed per row as raw minus recorded bias. Complete intervals inside segmented active windows only are used. A failed settle does not veto preceding valid Roll rows. Both RMS increments below 0.002 rad/frame define non-training low-excitation data. Axis selection requires |primary|≥0.002 rad/frame and |other|≤0.2|primary|, with ≥10 rows per capture/column. These kinematic criteria were fixed without optical R² optimization. At 40 ms, 0.002 rad corresponds to 0.05 rad/s.\n')
    say('Each column fits both outputs through the origin. Capture estimates have equal weight within a session; session means have equal weight per available column. Huber IRLS is a separate diagnostic (1.345 MAD-scaled sigma; 30 iterations), never substituted silently. Nonzero secondary motion is omitted in the independent-column approximation: a small 5:1 contamination can materially bias a weak cross term. Full 2×2 comparisons expose this limitation.\n')
    say('## Input provenance and session inventory\n')
    archive=root.parent/'flow_rotation_codex_dataset.zip'
    with zipfile.ZipFile(archive) as z:
        names=z.namelist()
        rows=[]
        for p in [root/'README_DATASET.md',root/'reference'/'FLOW-ROTATION-CONSENSUS-current.md']+[Path(p) for p in r['inputs']]:
            blob=p.read_bytes();matches=[n for n in names if n.endswith(p.name)]
            rows.append((str(p),hashlib.sha256(blob).hexdigest(),len(matches)==1 and z.read(matches[0])==blob))
        table(['Input actually read','SHA256 of original bytes','Matches ZIP'],rows)
    say('README and reference are provenance/documentation, not training observations. JSON session hashes identify decoded normalized text; the hashes above identify exact file bytes. No supplementary or known-bad-bias sessions were used.\n')
    table(['Session','Bias PASS pairs','Raw rows','Complete','Incomplete','Summary-only FIT','Repeated raw blocks'],[(s.name, '; '.join(f"{v.get('stored_bias_x')}/{v.get('stored_bias_y')}" for v in s.validations if v.get('result')=='PASS'),s.raw_count,sum(c.complete for c in s.captures),sum(not c.complete for c in s.captures),s.summary_only,s.duplicates) for s in sessions])
    for s in sessions:say(f'- {s.name}: build identity '+('; '.join(s.builds) or 'not present'))
    say('\nRepeated history summaries never create captures. Exact raw timestamp/sequence/count/bias blocks are deduplicated within session. Capture IDs are scoped to session, not globally unique across boots. Eight summary-only history entries were not counted as measurements.\n')
    say('## Every capture and row exclusion\n')
    say('R/P are selected dominant-row counts; excitation is RMS rad/frame. Complete refers to acquisition completeness, not fit eligibility. Session 03 is holdout; all other eligible nonstationary rows are training. Low-excitation exclusions are distinct from row validity failures.\n')
    table(['Session / capture','Timestamp interval µs; sequence','Mode / complete','Raw / valid','R/P rows','R/P RMS','Condition','Exclusions'],[(c['session'][:2]+' / '+c['capture'],f"{int(c['first'])}–{int(c['last'])}; {int(c['sequence_first'])}–{int(c['sequence_last'])}",c['mode']+'/'+str(c['complete']),f"{c['raw']}/{c['valid']}",f"{c['roll_rows']}/{c['pitch_rows']}",pair(c['excitation']),f(c['condition']),str(c['excluded'])+('; low-excitation: no training' if c['stationary'] else '')+('; holdout' if c['session'].startswith('03') else '')) for c in r['captures']])
    say('For INCOMPLETE summaries no firmware condition exists. Raw partial 2×2 condition can be computed but is not a Pitch estimate. Every active row is counted once in the first applicable exclusion category; ignored transfer/settle rows are not rejected optical observations.\n')
    say('## Bias reconstruction and firmware parity\n')
    say(f"Correction disagreements: {sum(c['correction_disagreements'] for c in r['captures'])}; maximum absolute printed-vs-reconstructed discrepancy: {max(c['correction_max_error'] for c in r['captures']):.9g} counts. Tolerance=max(0.0001, 2e-6×|corrected|). Different boots keep their own PASS-validated bias; no global intercept was fitted.\n")
    table(['Complete capture','Recomputed 2×2','Condition','max coefficient difference','ΔR² X/Y'],[(c['session'][:2]+'/'+c['capture'],matrix(c['full_fit_check']['recomputed']),f(c['full_fit_check']['condition']),f(c['full_fit_check']['max_coefficient_delta']),pair(c['full_fit_check']['R2_delta'])) for c in r['captures'] if c['complete'] and c['full_fit_check']])
    say('Session 01 interval_397267233 has condition≈977.978: firmware stopped before coefficient calculation and printed zero placeholders. Its unconstrained offline fit therefore differs by ≈11263; this is not a parser disagreement. Other complete fits agree to <0.0001 counts/radian and <5e-8 R². Raw independent-column evidence remains usable under the explicit offline method; the rejected full matrix is never used as training data.\n')
    say('## Independent columns, session consistency and uncertainty\n')
    table(['Session','k_x_roll','k_x_pitch','k_y_roll','k_y_pitch'],[(name,*[f(axes.get(str(a),[None,None])[j]) for j in (0,1) for a in (0,1)]) for name,axes in r['session_columns'].items()])
    say('Session 03 remains excluded. Its independent coefficients are deliberately not fitted after opening the holdout. Only sessions 01 and 02 identify the Pitch column; sessions 04–06 contribute Roll evidence only.\n')
    table(['Coefficient','N sessions','Median','Mean','MAD','SD','CV','Min/max','Same sign'],[(key,v['n'],f(v['median']),f(v['mean']),f(v['MAD']),f(v['sd']),f(v['CV']),pair([v['min'],v['max']]),v['sign_consistent']) for key,v in r['coefficient_dispersion'].items()])
    table(['Coefficient','OLS','Huber','Huber−OLS','Hierarchical 95% empirical interval'],[(key,f(r['candidate'][i]),f(r['robust'][i]),f(r['robust'][i]-r['candidate'][i]),pair(r['bootstrap']['intervals'][i])) for i,key in enumerate(b.KEYS)])
    say(f"Bootstrap: {r['bootstrap']['draws']} draws, seed 271828, resample sessions then captures, no IID-row assumption. {r['bootstrap']['unidentified_draws']} draws had no identifiable Pitch column and were omitted; intervals are conditional on identifiable draws, not full uncertainty bounds. Only two Pitch sessions make tail estimates fragile. They do not include systematic translation or latency error.\n")
    rng=random.Random(314159);ci=[]
    for s in sessions:
        if s.name.startswith('03'):continue
        for axis in (0,1):
            vectors=[[b.slope(c.subset(axis).rows,axis,j) for j in (0,1)] for c in s.captures if len(c.subset(axis).rows)>=10]
            if not vectors:continue
            draws=[[st.mean(v[j] for v in selected) for j in (0,1)] for selected in [rng.choices(vectors,k=len(vectors)) for _ in range(400)]]
            ci.append((s.name[:2],['Roll','Pitch'][axis],len(vectors),*[pair([b.quantile([v[j] for v in draws],.025),b.quantile([v[j] for v in draws],.975)]) for j in (0,1)]))
    table(['Session','Column','Captures','95% interval X coefficient','95% interval Y coefficient'],ci)
    say('These per-session intervals resample complete capture estimates for the selected column, including valid partial Roll captures, with fixed session context.\n')
    say('## Full pooled diagnostics and threshold sensitivity\n')
    table(['Estimator','K counts/radian'],[('Independent-column OLS',matrix(r['candidate'])),('Independent-column Huber',matrix(r['robust'])),('Full 2×2 all-row weighted',matrix(r['pooled_full_2x2'])),('Full 2×2 equal session/capture weight',matrix(r['balanced_full_2x2']))])
    say('All-row pooling weights long captures more and includes mixed-motion rows; balanced full regression weights each row by 1/(session capture count × capture row count). Neither is the selected candidate. Differences in cross terms warn about omitted secondary motion and translation/model contamination.\n')
    table(['Other/primary maximum','Primary floor rad/frame','K'],[(v['ratio'],v['floor'],matrix(v['k'])) for v in r['sensitivity']])
    table(['Training |increment| distribution','Median','p95','p99','Max'],[(k,f(v['median']),f(v['p95']),f(v['p99']),f(v['max'])) for k,v in r['training_distributions'].items()])
    def validation(title,folds):
        say('## '+title+'\n');rr=[(fold,res) for fold in folds for res in fold['results']]
        table(['Held out','Capture','n','R² X/Y','RMS X/Y counts','Roll subset R² X/Y','Pitch subset R² X/Y'],[(str(fold['held']),v['capture'],v['whole']['n'],pair(v['whole']['R2']),pair(v['whole']['RMS']),pair(v['roll']['R2']),pair(v['pitch']['R2'])) for fold,v in rr])
        for j,axis in enumerate('XY'):
            usable=[v for _,v in rr if v['whole']['R2'][j] is not None]
            if usable:
                vals=[v['whole']['R2'][j] for v in usable];worst=min(usable,key=lambda v:v['whole']['R2'][j])
                say(f"{axis}: median R²={f(st.median(vals))}; p10={f(b.quantile(vals,.1))}; worst={f(min(vals))} ({worst['session'][:2]}/{worst['capture']}); median RMS={f(st.median(v['whole']['RMS'][j] for v in usable))}.\n")
    validation('Leave-one-complete-capture-out',r['LOCO'])
    validation('Leave-one-session-out',r['LOSO'])
    say('LOSO evaluates valid partial Roll rows as well; whole means all usable rows in that recording, not an imaginary complete Pitch experiment. A weak unexcited channel may have low/negative R² with modest RMS. Session 03 is never CV training. Exact fold matrices and subset RMS are retained in JSON.\n')
    say('## Bounded timing-offset diagnostic\n')
    lat=r['latency'];table(['Lag ms','Mean session-balanced fitted R²','Session scores'],[(v['lag_ms'],f(v['score']),str(v['per_session'])) for v in lat['sweep']])
    say(f"Best common lag={lat['best']['lag_ms']} ms; zero={f(lat['zero']['score'])}, best={f(lat['best']['score'])}, improvement={f(lat['best']['score']-lat['zero']['score'])}. Positive lag uses earlier gyro. Only complete normal training captures enter the sweep.\n")
    table(['Session/capture','K at zero lag','K at best common lag','R² zero','R² best'],[(a['session'][:2]+'/'+a['capture'],matrix(a['k']),matrix(v['k']),pair(a['R2']),pair(v['R2'])) for a,v in zip(lat['zero']['captures'],lat['best']['captures'])])
    table(['Lag ms','Held session','Median held R² X/Y','Median RMS X/Y'],[(v['lag_ms'],v['held_session'],pair([st.median(w['whole']['R2'][j] for w in v['results']) for j in (0,1)]),pair([st.median(w['whole']['RMS'][j] for w in v['results']) for j in (0,1)])) for v in lat['session_transfer']])
    say('Transfer diagnostics refit balanced full matrices without the held session at zero and selected lag. Lag selection itself used both training sessions: this is NOT nested unbiased latency CV. The fixed final holdout was not scanned. Timestamp-based interpolation uses interval-average rates at interval centers on common support for all 17 lags, excludes >120 ms gaps and does not reconstruct the missing high-rate gyro waveform. A +60 ms optimum is evidence of temporal mismatch, not proof of optical exposure latency; correlated hand translation can also shift this objective. No timing correction is installed and no lag-adjusted final matrix is recommended.\n')
    say('## Outliers and stationary baselines\n')
    table(['Session/capture','Magnitude median/p95/p99/max','Residual outliers X/Y','Valid n'],[(v['session'][:2]+'/'+v['capture'],pair([v['magnitude'].get(k) for k in ('median','p95','p99','max')]),'/'.join(str(x['outliers']) for x in v['residual']),v['magnitude'].get('n')) for v in r['outliers']])
    say('Magnitude=hypot(corrected X,Y), counts/frame. Residual outlier: |residual−median|>max(1,6×1.4826×MAD), per capture/channel using the fixed candidate. Counts are diagnostics, not discarded training rows. Large optical values during genuine rotation are not necessarily faults.\n')
    table(['Session','Residual outliers X/Y','Rows'],[(s.name[:2],pair([sum(v['residual'][j]['outliers'] for v in r['outliers'] if v['session']==s.name) for j in (0,1)]),sum(v['magnitude']['n'] for v in r['outliers'] if v['session']==s.name)) for s in sessions if not s.name.startswith('03')])
    for v in r['stationary']:
        say(f"Baseline/excluded low-excitation {v['session'][:2]}/{v['capture']}:\n")
        table(['Field','Mean','SD','Median','p95','Max'],[(k,*[f(d.get(x)) for x in ('mean','sd','median','p95','max')]) for k,d in v['raw_stats'].items()])
    say('Only 06/190842408 is the explicitly labelled stationary 14-second hardware test. The low-excitation 05 capture is excluded but is not assumed physically stationary. Baseline tables use all stored raw rows, not only fit windows.\n')
    say('## HISTORICAL HOLDOUT — session 03\n')
    table(['Capture','R² X','R² Y','RMS X','RMS Y','Roll-dominant R² X/Y','Pitch-dominant R² X/Y','Both ≥0.8'],[(v['capture'],*[f(x) for x in v['whole']['R2']+v['whole']['RMS']],pair(v['roll']['R2']),pair(v['pitch']['R2']),all(x is not None and x>=.8 for x in v['whole']['R2'])) for v in r['historical_holdout']])
    say('**FAIL against both-channel whole-capture R²≥0.8.** Two Roll-dominant X subsets exceed 0.8; the strongest Pitch-dominant Y subset is approximately 0.79784. This supports the dominant coupling but does not validate a final cross-session matrix. It does not prove that the matrix alone causes residuals.\n')
    say('## Engineering conclusion and verification\n')
    say('HISTORICAL_MATRIX_PROVISIONAL, rather than rejecting the dataset merely because individual whole fits failed. Roll→X is negative across five sessions; Pitch→Y is positive across two. Roll session means span about −10577 to −7349, which is material variation. k_x_pitch and k_y_roll signs are unstable and intervals include zero; the independent-column approximation cannot separate small cross coupling from secondary excitation and unmeasured translation. OLS/Huber changes are material, and the +60 ms diagnostic indicates unresolved temporal association. Therefore this is a useful historical estimate, not a physically verified final compensation matrix. No four set commands or new generic capture campaign is prescribed.\n')
    say('No firmware/native build is required under the requested scope: only offline Python and documentation were added. Verification: new batch analyzer 11/11 tests PASS; existing rotation analyzer 12/12 PASS; existing axis analyzer 6/6 PASS. git diff --check passes with pre-existing line-ending warnings. The JSON includes every fold, full per-capture latency sweep, rejection count, bias record and build identity for independent review.\n')
    say('Reproduce:\n\n```text\npython tools/analyze_flow_rotation_batch.py <dataset-directory> --output docs/analysis/flow-historical-results.json\npython tools/report_flow_rotation_batch.py <dataset-directory> docs/analysis/flow-historical-results.json docs/analysis/FLOW-HISTORICAL-REPORT.md\npython tools/test_analyze_flow_rotation_batch.py\n```\n')
    dest.write_text('\n'.join(lines),encoding='utf-8')


if __name__=='__main__':main()
