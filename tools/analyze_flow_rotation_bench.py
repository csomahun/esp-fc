"""Fixed-matrix bench comparison; no hardware access, fitting or latency shift."""
import argparse
import collections
import json
import math
import re
from pathlib import Path

MODELS = {'FULL': (-9192.99,189.87,-233.58,9369.13),
          'DIAGONAL': (-9192.99,0.,0.,9369.13)}
MIN_ANGLE = .002  # rad/frame, existing rotation excitation floor
MIN_ROWS = 10

def parse(text):
    rows=[]; seen=set(); excluded=collections.Counter()
    for line in text.splitlines():
        if not line.startswith('FLOWTIME sequence='): continue
        try:
            d={k:float(v) for k,v in re.findall(r'(\w+)=([^\s]+)',line) if k not in ('physical_rx_us','exposure_us')}
            keys=('sequence','frame_poll_us','raw_x','raw_y','bias_x','bias_y','corrected_x','corrected_y','delta_roll','delta_pitch','timing_valid','coverage_valid','gyro_coverage_valid','bias_valid')
            if any(k not in d or not math.isfinite(d[k]) for k in keys): raise ValueError()
        except ValueError:
            excluded['missing_or_nonfinite']+=1;continue
        identity=(d['sequence'],d['frame_poll_us'])
        if identity in seen: excluded['duplicate']+=1;continue
        seen.add(identity)
        if any(d[k]!=1 for k in ('timing_valid','coverage_valid','gyro_coverage_valid','bias_valid')):
            excluded['invalid']+=1;continue
        if any(abs(d['raw_'+a]-d['bias_'+a]-d['corrected_'+a])>.002 for a in ('x','y')):
            excluded['correction_mismatch']+=1;continue
        rows.append(d)
    return rows,dict(excluded)

def rms(x): return math.sqrt(sum(v*v for v in x)/len(x))
def corr(x,y):
    a=[v-sum(x)/len(x) for v in x];b=[v-sum(y)/len(y) for v in y]
    den=math.sqrt(sum(v*v for v in a)*sum(v*v for v in b))
    return sum(v*w for v,w in zip(a,b))/den if den>1e-12 else None

def metrics(rows,axis,k):
    main=0 if axis=='ROLL' else 1
    selected=[d for d in rows if abs(d['delta_roll' if main==0 else 'delta_pitch'])>=MIN_ANGLE and abs(d['delta_roll' if main==0 else 'delta_pitch'])>=3*abs(d['delta_pitch' if main==0 else 'delta_roll'])]
    if not selected:return {'n':0,'category':'ROTATION_BENCH_MARGINAL'}
    c=[[d['corrected_x'],d['corrected_y']] for d in selected]
    p=[[k[0]*d['delta_roll']+k[1]*d['delta_pitch'],k[2]*d['delta_roll']+k[3]*d['delta_pitch']] for d in selected]
    t=[[a-b for a,b in zip(x,y)] for x,y in zip(c,p)]
    before=[rms([v[j] for v in c]) for j in range(2)];after=[rms([v[j] for v in t]) for j in range(2)]
    ratio=after[main]/before[main] if before[main]>1e-9 else None
    correlations=[corr([v[j] for v in p],[v[j] for v in c]) for j in range(2)]
    energy=sum(v[main]**2 for v in c)
    projection=sum(x[main]*y[main] for x,y in zip(t,c))/energy if energy>1e-12 else None
    r2=[]
    for j in range(2):
        mean=sum(v[j] for v in c)/len(c);ss=sum((v[j]-mean)**2 for v in c)
        r2.append(1-sum(v[j]**2 for v in t)/ss if ss>1e-12 else None)
    fail=ratio is not None and (ratio>1 or projection<-.1 or (correlations[main] is not None and correlations[main]<=0))
    passed=len(c)>=MIN_ROWS and ratio is not None and ratio<=.5 and correlations[main] is not None and correlations[main]>=.8 and projection>=-.1 and after[1-main]<=max(5.,1.1*before[1-main])
    return dict(n=len(c),before_rms=before,residual_rms=after,main_ratio=ratio,reduction_percent=None if ratio is None else 100*(1-ratio),cross_rms=after[1-main],residual_mean=[sum(v[j] for v in t)/len(t) for j in range(2)],correlation=correlations,R2=r2,residual_projection=projection,signal='INCREASED' if ratio is not None and ratio>1 else 'REDUCED' if ratio is not None and ratio<1 else 'UNCHANGED_OR_UNDEFINED',category='ROTATION_BENCH_FAIL' if fail else 'ROTATION_BENCH_PASS' if passed else 'ROTATION_BENCH_MARGINAL')

def analyze(paths):
    trials=[]; fingerprints=set()
    for axis,path in paths:
        rows,excluded=parse(Path(path).read_text(encoding='utf-8-sig'))
        # Reject repeated/overlapping input files as independent evidence.
        ids=frozenset((d['sequence'],d['frame_poll_us']) for d in rows)
        overlap=any(ids & prior for prior in fingerprints)
        if ids:fingerprints.add(ids)
        trials.append(dict(axis=axis,file=str(path),excluded=excluded,overlap=overlap,models={name:metrics(rows,axis,k) for name,k in MODELS.items()}))
    overall={}
    for name in MODELS:
        good=[t for t in trials if not t['overlap']]
        categories=[t['models'][name]['category'] for t in good]
        enough=all(sum(t['axis']==axis for t in good)>=2 for axis in ('ROLL','PITCH'))
        overall[name]='ROTATION_BENCH_FAIL' if 'ROTATION_BENCH_FAIL' in categories else 'ROTATION_BENCH_PASS' if enough and all(c=='ROTATION_BENCH_PASS' for c in categories) else 'ROTATION_BENCH_MARGINAL'
    paired=[]
    for t in trials:
        if t['overlap']:continue
        a=t['models']['FULL'];d=t['models']['DIAGONAL']
        if a.get('main_ratio') is not None and d.get('main_ratio') is not None:
            paired.append(dict(file=t['file'],axis=t['axis'],full_reduction_advantage_percentage_points=100*(d['main_ratio']-a['main_ratio']),full_cross_rms_advantage=d['cross_rms']-a['cross_rms']))
    selection='UNDECIDED: insufficient or inconsistent bench evidence'
    if all(v=='ROTATION_BENCH_PASS' for v in overall.values()):
        if paired and all(abs(p['full_reduction_advantage_percentage_points'])<=5 and abs(p['full_cross_rms_advantage'])<=5 for p in paired):
            selection='DIAGONAL_FOR_FURTHER_TESTING: within practical 5 percentage-point / 5-count margins; not statistical noise equivalence'
        elif paired and all(p['full_reduction_advantage_percentage_points']>=0 and p['full_cross_rms_advantage']>=0 for p in paired) and all(any(p['axis']==axis and (p['full_reduction_advantage_percentage_points']>5 or p['full_cross_rms_advantage']>5) for p in paired) for axis in ('ROLL','PITCH')):
            selection='FULL_FOR_FURTHER_TESTING: consistent paired improvement on both axes'
    elif overall['DIAGONAL']=='ROTATION_BENCH_PASS':selection='DIAGONAL_FOR_FURTHER_TESTING: only diagonal passed'
    elif overall['FULL']=='ROTATION_BENCH_PASS':selection='FULL_FOR_FURTHER_TESTING: only full passed'
    return dict(criteria=dict(min_angle_rad=MIN_ANGLE,dominance_ratio=3,min_rows=MIN_ROWS,pass_max_main_ratio=.5,pass_min_correlation=.8,min_residual_projection=-.1,cross_allowance='max(5 counts, 1.1 * before RMS)',minimum_trials_per_axis=2),trials=trials,overall=overall,paired_comparison=paired,selection=selection,bench_screen_pass=bool(trials) and any(v=='ROTATION_BENCH_PASS' for v in overall.values()))

def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--roll',nargs='+',default=[]);p.add_argument('--pitch',nargs='+',default=[]);p.add_argument('--output')
    a=p.parse_args();result=analyze([('ROLL',f) for f in a.roll]+[('PITCH',f) for f in a.pitch]);text=json.dumps(result,indent=2,allow_nan=False)
    if a.output:Path(a.output).write_text(text+'\n',encoding='utf-8')
    else:print(text)
if __name__=='__main__':main()
