#!/usr/bin/env python3
"""Read-only FLOWROT raw captures: same fit gates and bounded median consensus.
No serial connection, flight configuration mutation or third-party dependencies.
"""
import argparse
import json
import math
import re
import statistics as st
from pathlib import Path


def fields(line):
    result = {}
    for k, v in re.findall(r'(\w+)=([^,\s]+)', line):
        try:
            result[k] = float(v)
        except ValueError:
            result[k] = v
    return result


def usable(v):
    keys = ('flow_dt_s', 'delta_roll_rad', 'delta_pitch_rad', 'corrected_x',
            'corrected_y', 'attitude_roll_rad', 'attitude_pitch_rad')
    return (all(isinstance(v.get(k), (int, float)) and math.isfinite(v[k]) for k in keys)
            and all(v.get(k) == 1 for k in ('calibration_valid', 'flow_timing_valid', 'gyro_timing_valid'))
            and .005 <= v['flow_dt_s'] <= .12
            and abs(v['attitude_roll_rad']) <= .349066 and abs(v['attitude_pitch_rad']) <= .349066)


def condition(a, b, d):
    root = math.sqrt((a-d)**2+4*b*b)
    lo = (a+d-root)/2
    return (a+d+root)/2/lo if lo > 0 else math.inf


def segment_phase(elapsed):
    if 1000000 <= elapsed < 4000000: return 'ROLL_FIT'
    if 4000000 <= elapsed < 7000000: return 'TRANSFER_IGNORED'
    if 7000000 <= elapsed < 8000000: return 'SETTLE_IGNORED'
    if 8000000 <= elapsed < 11000000: return 'PITCH_FIT'
    return 'STILL'


def active_row(v):
    if not all(k in v for k in ('timestamp_us','interval_start_us','elapsed_us')): return False
    elapsed=int(v['elapsed_us'])
    dt=(int(v['timestamp_us'])-int(v['interval_start_us'])) & 0xffffffff
    phase=segment_phase(elapsed)
    return 0 < dt <= 120000 and phase in ('ROLL_FIT','PITCH_FIT') and segment_phase(elapsed-dt)==phase


def fit(rows, fixed=None, segmented=False):
    if segmented: rows=[v for v in rows if active_row(v)]
    windows_present = not segmented or all(any(usable(v) and segment_phase(v["elapsed_us"])==p for v in rows) for p in ("ROLL_FIT","PITCH_FIT"))
    good = [v for v in rows if usable(v)]
    n = len(good)
    f = dict(eligible=False, accepted=n, rejected=len(rows)-n, reason='too_few_samples',
             k=[0.]*4, r2=[0., 0.], rms=[0., 0.], condition=math.inf, jitter=math.inf)
    if not n:
        return f
    a = [v['delta_roll_rad'] for v in good]
    b = [v['delta_pitch_rad'] for v in good]
    aa, ab, bb = sum(x*x for x in a), sum(x*y for x, y in zip(a, b)), sum(x*x for x in b)
    det = aa*bb-ab*ab
    f['excitation'] = [math.sqrt(aa/n), math.sqrt(bb/n)]
    f['condition'] = condition(aa, ab, bb)
    dt = [v['flow_dt_s'] for v in good]
    f['jitter'] = st.pstdev(dt)/st.mean(dt)
    if det > 0:
        for j, key in enumerate(('corrected_x', 'corrected_y')):
            y = [v[key] for v in good]
            ay, by = sum(x*z for x, z in zip(a, y)), sum(x*z for x, z in zip(b, y))
            ka, kb = fixed[j*2:j*2+2] if fixed is not None else ((ay*bb-by*ab)/det, (by*aa-ay*ab)/det)
            f['k'][j*2:j*2+2] = [ka, kb]
            sse = sum((z-ka*x-kb*w)**2 for x, w, z in zip(a, b, y))
            total = sum((z-st.mean(y))**2 for z in y)
            f['rms'][j] = math.sqrt(sse/n)
            f['r2'][j] = 1-sse/total if total > 1e-12 else 0
    gates = [
        (windows_present, "missing_active_window"),
        (n >= 25 and f['rejected'] <= n//4, 'too_few_samples'),
        (bool(rows) and all(v.get('calibration_valid') == 1 for v in rows), 'bias_invalid_during_capture'),
        (f['excitation'][0] >= .002, 'single_capture_needs_Roll_then_Pitch_motion'),
        (f['excitation'][1] >= .002, 'single_capture_needs_Pitch_then_Roll_motion'),
        (det > 0 and f['condition'] <= 100, 'single_capture_needs_independent_Roll_then_Pitch_segments'),
        (f['jitter'] <= .3, 'excessive_frame_timing_jitter'),
        (all(math.isfinite(x) and abs(x) <= 100000 for x in f['k']), 'coefficients_out_of_range'),
        (all(math.isfinite(x) and x >= .8 for x in f['r2']), 'poor_fit_possible_translation_or_noise')]
    f['gates'] = dict((reason, ok) for ok, reason in gates)
    f['reason'] = next((reason for ok, reason in gates if not ok), 'PROPOSAL_ONLY_NOT_APPLIED')
    f['eligible'] = all(ok for ok, _ in gates)
    return f


def read_captures(path):
    captures, rows, segments = [], [], {}
    for line in Path(path).read_text(encoding='utf-8-sig', errors='replace').splitlines():
        if line.startswith('FLOWROT,'):
            rows.append(fields(line))
        elif line.startswith('FLOWROT SEGMENTS '):
            segments=fields(line)
        elif line.startswith('FLOWROT FIT '):
            meta = fields(line)
            required = ('capture_id', 'revision', 'bias_epoch', 'bias_x', 'bias_y')
            segmented = meta.get("mode") == "SEGMENTED"
            f = fit(rows, segmented=segmented)
            if not rows or any(k not in meta for k in required):
                f.update(eligible=False, reason='missing_raw_rows_or_context_metadata')
            elif (len(rows) != (meta.get('stored_rows', -1) if segmented else meta.get('accepted_samples', 0)+meta.get('rejected_samples', 0))
                  or any(v.get('bias_x') != meta['bias_x'] or v.get('bias_y') != meta['bias_y'] for v in rows)):
                f.update(eligible=False, reason='incomplete_or_changed_capture')
            if segmented:
                if not segments or segments.get('settle_passed') != 1:
                    f.update(eligible=False, reason='pitch_settle_failed')
                if any(v.get('phase') != segment_phase(v.get('elapsed_us', -1)) or v.get('fit_window') != int(active_row(v)) for v in rows):
                    f.update(eligible=False, reason='segment_metadata_mismatch')
            if meta.get('status') == 'INCOMPLETE':
                f = dict(eligible=False, incomplete=True, reason=meta.get('quality','capture_incomplete'), accepted=0, rejected=0)
            if meta.get('quality') in ('configuration_changed_or_dropped','configuration_or_bias_changed','pitch_settle_failed'):
                f.update(eligible=False, reason=meta['quality'])
            captures.append(dict(meta=meta, rows=rows, fit=f, segments=segments, source=str(path)))
            rows, segments = [], {}
    return captures


def context(c):
    return tuple(c['meta'].get(k) for k in ('revision', 'bias_epoch', 'bias_x', 'bias_y'))


def sign(x):
    return (x > 0)-(x < 0)


def consensus(captures):
    captures = captures[-8:]
    result = dict(valid=False, reason='insufficient_independent_captures', eligible=0, used=0, outliers=0)
    ids = [c['meta'].get('capture_id') for c in captures]
    if len(set(ids)) != len(ids):
        return dict(result, reason='duplicate_or_overlapping_capture')
    if captures and any(context(c) != context(captures[0]) for c in captures):
        return dict(result, reason='context_changed_reset_history')
    for prev, cur in zip(captures, captures[1:]):
        if prev['rows'] and cur['rows'] and not 0 < ((int(cur['rows'][0]['timestamp_us'])-int(prev['rows'][-1]['timestamp_us'])) & 0xffffffff) < 0x80000000:
            return dict(result, reason='duplicate_or_overlapping_capture')
    fs = [c['fit'] for c in captures if c['fit']['eligible']]
    result['eligible'] = len(fs)
    if len(fs) < 5:
        return result
    center = [st.median(f['k'][j] for f in fs) for j in range(4)]
    mad = [st.median(abs(f['k'][j]-center[j]) for f in fs) for j in range(4)]
    if any(sign(f['k'][j]) != sign(center[j]) for f in fs for j in range(4)):
        return dict(result, reason='coefficient_sign_inconsistent')
    dom = [int(abs(center[j*2+1]) > abs(center[j*2])) for j in range(2)]
    if dom[0] == dom[1] or any(int(abs(f['k'][j*2+1]) > abs(f['k'][j*2])) != dom[j] for f in fs for j in range(2)):
        return dict(result, reason='dominant_axes_inconsistent')
    used = [f for f in fs if all(abs(f['k'][j]-center[j]) <= max(3*1.4826*mad[j], .15*max(abs(center[j//2*2]), abs(center[j//2*2+1]))) for j in range(4))]
    result.update(used=len(used), outliers=len(fs)-len(used))
    if len(used) < 4 or result['outliers']*5 > len(fs):
        return dict(result, reason='too_many_coefficient_outliers')
    k = [st.median(f['k'][j] for f in used) for j in range(4)]
    stats = []
    for j in range(4):
        values = [f['k'][j] for f in used]
        norm = max(abs(k[j//2*2]), abs(k[j//2*2+1]))
        stats.append(dict(median=k[j], min=min(values), max=max(values), spread=max(values)-min(values),
                          MAD=st.median(abs(v-k[j]) for v in values),
                          spread_over_row_dominant=(max(values)-min(values))/norm if norm else math.inf))
    cond = condition(k[0]**2+k[2]**2, k[0]*k[1]+k[2]*k[3], k[1]**2+k[3]**2)
    result.update(k=k, coefficients=stats, matrix_condition=cond,
                  condition_range=[min(f['condition'] for f in used), max(f['condition'] for f in used)],
                  R2_ranges=[[min(f['r2'][j] for f in used), max(f['r2'][j] for f in used)] for j in range(2)],
                  RMS_ranges=[[min(f['rms'][j] for f in used), max(f['rms'][j] for f in used)] for j in range(2)])
    if any(d['spread_over_row_dominant'] > .15 for d in stats):
        return dict(result, reason='coefficient_spread_exceeds_15_percent_of_row_dominant')
    if cond > 100 or not math.isfinite(cond):
        return dict(result, reason='consensus_matrix_ill_conditioned')
    return dict(result, valid=True, reason='repeatable_candidate_holdout_required')


def validate(training, proposed, holdout):
    if not proposed['valid']:
        return dict(eligible=False, reason='consensus_not_eligible')
    if any(context(c) != context(holdout) for c in training[-8:]):
        return dict(eligible=False, reason='context_changed')
    if not holdout['fit']['eligible']:
        return dict(eligible=False, reason=holdout['fit']['reason'])
    first = int(holdout['rows'][0]['timestamp_us'])
    if any(c['meta'].get('capture_id') == holdout['meta'].get('capture_id') or
           (c['rows'] and not 0 < ((first-int(c['rows'][-1]['timestamp_us'])) & 0xffffffff) < 0x80000000) for c in training[-8:]):
        return dict(eligible=False, reason='capture_not_independent')
    return fit(holdout['rows'], proposed['k'], segmented=holdout['meta'].get('mode')=='SEGMENTED')


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('captures', nargs='+', help='saved complete FLOWROT CLI logs in acquisition order')
    ap.add_argument('--holdout', help='separate new complete capture; never added to training')
    ap.add_argument('--recommend', action='store_true', help='print settings only after consensus and hold-out PASS')
    ap.add_argument('--compare', action='store_true', help='compare whole-row fit against segmented active windows, diagnostic only')
    args = ap.parse_args()
    captures = [c for path in args.captures for c in read_captures(path)]
    result = consensus(captures)
    report = dict(captures=[dict(meta=c['meta'], fit=c['fit'], source=c['source']) for c in captures], consensus=result, NOT_APPLIED=True, NOT_SAVED=True)
    held = read_captures(args.holdout) if args.holdout else []
    check = validate(captures, result, held[0]) if len(held) == 1 else dict(eligible=False, reason='one_new_holdout_required')
    report['holdout'] = check
    if args.compare:
        report['comparison']=[dict(capture_id=c['meta'].get('capture_id'), normal_whole_capture_fit=fit(c['rows']), segmented_active_window_fit=c['fit']) for c in captures if c['meta'].get('mode')=='SEGMENTED' and not c['fit'].get('incomplete')]
    print(json.dumps(report, indent=2, allow_nan=True))
    if args.recommend and result['valid'] and check['eligible']:
        print('RECOMMENDED ONLY - NOT APPLIED - NOT SAVED')
        for name, value in zip(('x_roll', 'x_pitch', 'y_roll', 'y_pitch'), result['k']):
            print(f'set flow_rot_{name} {value:.9g}')


if __name__ == '__main__':
    main()
