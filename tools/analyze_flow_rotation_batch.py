#!/usr/bin/env python3
"""Read-only historical FLOWROT batch identification. Standard library only."""
import argparse, bisect, collections, dataclasses, hashlib, json, math, random, statistics as st
from pathlib import Path
from analyze_flow_rotation import fields, usable, active_row, fit, condition

KEYS=('k_x_roll','k_x_pitch','k_y_roll','k_y_pitch')
@dataclasses.dataclass
class RawRow:
    values: dict
    line: int
@dataclasses.dataclass
class AxisSubset:
    axis: int
    rows: list
@dataclasses.dataclass
class Capture:
    session: str
    id: str
    mode: str
    raw: list
    meta: dict
    rows: list=dataclasses.field(default_factory=list)
    rejected: dict=dataclasses.field(default_factory=dict)
    complete: bool=False
    stationary: bool=False
    context_ok: bool=True
    correction_errors: int=0
    correction_max: float=0
    rms: list=dataclasses.field(default_factory=list)
    firmware_check: dict=dataclasses.field(default_factory=dict)
    def subset(self,axis,ratio=.2,floor=.002):
        primary=('delta_roll_rad','delta_pitch_rad')[axis];other=('delta_pitch_rad','delta_roll_rad')[axis]
        rows=[] if self.stationary or not self.context_ok or (self.mode=='NORMAL' and not self.complete) else [r for r in self.rows if abs(r[primary])>=floor and abs(r[other])<=ratio*abs(r[primary]) and (self.mode!='SEGMENTED' or r.get('phase')==('ROLL_FIT','PITCH_FIT')[axis])]
        return AxisSubset(axis,rows)
@dataclasses.dataclass
class Session:
    name: str
    captures: list
    validations: list
    builds: list
    raw_count: int
    summary_only: int
    duplicates: int
    sha256: str


def quantile(v,p):
    v=sorted(v)
    if not v:return None
    x=(len(v)-1)*p;i=int(x);return v[i]+(v[min(i+1,len(v)-1)]-v[i])*(x-i)
def describe(v):
    if not v:return {}
    median=st.median(v);mean=st.mean(v);sd=st.pstdev(v)
    return dict(n=len(v),median=median,mean=mean,MAD=st.median(abs(x-median) for x in v),sd=sd,CV=sd/abs(mean) if mean else None,min=min(v),max=max(v),p10=quantile(v,.1),p95=quantile(v,.95),p99=quantile(v,.99),sign_consistent=all(x>0 for x in v) or all(x<0 for x in v))
def parse_text(text,name):
    captures=[];rows=[];validations=[];builds=[];summary_only=duplicates=raw_count=0;seen=set();pending=None
    for line_no,line in enumerate(text.splitlines(),1):
        line=line.strip()
        if line.startswith('compiled=') or 'ESPF ESP32S3' in line:builds.append(line)
        if line.startswith('FLOW_BIAS_VALIDATE'):pending=fields(line)
        elif pending is not None and 'stored_bias_x=' in line:
            pending.update(fields(line));validations.append(pending);pending=None
        if line.startswith('FLOWROT,'):
            rows.append(RawRow(fields(line),line_no));raw_count+=1
        elif line.startswith('FLOWROT FIT '):
            meta=fields(line)
            if not rows:summary_only+=1;continue
            signature=tuple((r.values.get('timestamp_us'),r.values.get('sequence'),r.values.get('raw_x'),r.values.get('raw_y'),r.values.get('bias_x'),r.values.get('bias_y')) for r in rows)
            if signature in seen:duplicates+=1;rows=[];continue
            seen.add(signature)
            cid=str(int(meta['capture_id'])) if 'capture_id' in meta else 'interval_'+str(int(rows[0].values['timestamp_us']))
            captures.append(Capture(name,cid,str(meta.get('mode',rows[0].values.get('mode','NORMAL'))),rows,meta));rows=[]
    if rows:captures.append(Capture(name,'truncated_'+str(int(rows[0].values['timestamp_us'])),str(rows[0].values.get('mode','NORMAL')),rows,{}))
    session=Session(name,captures,validations,list(dict.fromkeys(builds)),raw_count,summary_only,duplicates,hashlib.sha256(text.encode()).hexdigest())
    for c in captures:prepare(c,validations)
    return session

def prepare(c,validations):
    c.rows=[];c.correction_errors=0;c.correction_max=0
    reasons=collections.Counter();biases={(r.values.get('bias_x'),r.values.get('bias_y')) for r in c.raw}
    c.context_ok=len(biases)==1 and not any(x in str(c.meta.get('quality','')) for x in ('configuration','bias_changed'))
    validated=all(all(isinstance(x,(int,float)) and math.isfinite(x) for x in b) and any(v.get('result')=='PASS' and abs(b[0]-v.get('stored_bias_x',1e9))<1e-4 and abs(b[1]-v.get('stored_bias_y',1e9))<1e-4 for v in validations) for b in biases)
    c.context_ok &= validated
    same_rows=[]
    for raw in c.raw:
        r=dict(raw.values)
        if not all(isinstance(r.get(k),(int,float)) and math.isfinite(r[k]) for k in ('raw_x','raw_y','bias_x','bias_y','corrected_x','corrected_y')):reasons['nonfinite_or_missing_counts']+=1;continue
        for axis in ('x','y'):
            expected=r['raw_'+axis]-r['bias_'+axis];err=abs(expected-r['corrected_'+axis]);c.correction_max=max(c.correction_max,err)
            if err>max(1e-4,abs(expected)*2e-6):c.correction_errors+=1
            r['corrected_'+axis]=expected
        if c.mode=='SEGMENTED' and not active_row(r):reasons['ignored_phase_or_crossing_interval']+=1;continue
        if r.get('calibration_valid')!=1:reasons['uncalibrated']+=1;continue
        if r.get('flow_timing_valid')!=1:reasons['flow_timing_invalid']+=1;continue
        if r.get('gyro_timing_valid')!=1:reasons['gyro_timing_invalid']+=1;continue
        if not usable(r):reasons['finite_dt_or_attitude_gate']+=1;continue
        same_rows.append(r)
        if not c.context_ok:reasons['context_not_independently_validated']+=1;continue
        c.rows.append(r)
    c.rejected=dict(reasons)
    c.rms=[math.sqrt(st.mean(r[k]**2 for r in c.rows)) if c.rows else 0 for k in ('delta_roll_rad','delta_pitch_rad')]
    c.stationary=max(c.rms)<.002
    expected=c.meta.get('stored_rows',c.meta.get('sample_count',c.meta.get('accepted_samples',0)+c.meta.get('rejected_samples',0)))
    c.complete=bool(c.meta) and expected==len(c.raw) and (c.mode=='NORMAL' or (c.meta.get('status')!='INCOMPLETE' and not any(x in str(c.meta.get('quality','')) for x in ('settle_failed','configuration')) and any(r.get('phase')=='PITCH_FIT' for r in c.rows)))
    # Same physical row gates, recomputed bias; summaries are comparison only.
    f=fit(same_rows)
    if all(k in c.meta for k in KEYS):
        c.firmware_check=dict(max_coefficient_delta=max(abs(f['k'][i]-c.meta[k]) for i,k in enumerate(KEYS)),R2_delta=[f['r2'][i]-c.meta.get('R2_'+a,0) for i,a in enumerate(('x','y'))],recomputed=f['k'],firmware=[c.meta[k] for k in KEYS],accepted=len(same_rows),firmware_accepted=c.meta.get('accepted_samples'),condition=f['condition'])

def slope(rows,axis,out,robust=False):
    key=('delta_roll_rad','delta_pitch_rad')[axis];ykey=('corrected_x','corrected_y')[out]
    x=[r[key] for r in rows];y=[r[ykey] for r in rows];den=sum(a*a for a in x)
    if den<=1e-16:return None
    beta=sum(a*b for a,b in zip(x,y))/den
    if robust:
        for _ in range(30):
            e=[b-beta*a for a,b in zip(x,y)];med=st.median(e);scale=max(1e-9,1.4826*st.median(abs(v-med) for v in e))
            weights=[min(1,1.345*scale/max(abs(v),1e-12)) for v in e]
            new=sum(w*a*b for w,a,b in zip(weights,x,y))/sum(w*a*a for w,a in zip(weights,x))
            if abs(new-beta)<1e-7*max(1,abs(beta)):beta=new;break
            beta=new
    return beta

def estimate(captures,robust=False,ratio=.2,floor=.002):
    groups=collections.defaultdict(lambda:collections.defaultdict(list))
    for c in captures:
        for axis in (0,1):
            rows=c.subset(axis,ratio,floor).rows
            if len(rows)<10:continue
            groups[c.session][axis].append([slope(rows,axis,j,robust) for j in (0,1)])
    by_session={name:{axis:[st.mean(v[j] for v in vectors) for j in (0,1)] for axis,vectors in axes.items()} for name,axes in groups.items()}
    k=[None]*4
    for axis in (0,1):
        values=[s[axis] for s in by_session.values() if axis in s]
        if values:
            for j in (0,1):k[j*2+axis]=st.mean(v[j] for v in values)
    return k,by_session

def metrics(rows,k):
    if not rows or any(v is None for v in k):return dict(n=len(rows),R2=[None,None],RMS=[None,None])
    r2=[];rms=[]
    for j,key in enumerate(('corrected_x','corrected_y')):
        ys=[r[key] for r in rows];mean=st.mean(ys);total=sum((y-mean)**2 for y in ys)
        sse=sum((r[key]-k[2*j]*r['delta_roll_rad']-k[2*j+1]*r['delta_pitch_rad'])**2 for r in rows)
        r2.append(1-sse/total if total>1e-12 else None);rms.append(math.sqrt(sse/len(rows)))
    return dict(n=len(rows),R2=r2,RMS=rms)
def evaluation(c,k):
    return dict(session=c.session,capture=c.id,complete=c.complete,whole=metrics(c.rows,k),roll=metrics(c.subset(0).rows,k),pitch=metrics(c.subset(1).rows,k))
def cv(captures,by_session=False):
    keys=sorted(set(c.session for c in captures)) if by_session else [(c.session,c.id) for c in captures if c.complete and not c.stationary]
    result=[]
    for key in keys:
        held=[c for c in captures if (c.session if by_session else (c.session,c.id))==key]
        train=[c for c in captures if c not in held];k,_=estimate(train)
        result.append(dict(held=key,k=k,results=[evaluation(c,k) for c in held if not c.stationary]))
    return result

def bootstrap(captures,n=400,seed=271828):
    rng=random.Random(seed);groups=collections.defaultdict(list)
    for c in captures:
        if not c.stationary and c.context_ok:groups[c.session].append(c)
    names=sorted(groups);values=[[] for _ in range(4)];skipped=0
    # Precompute each capture's sufficient independent-column estimates.
    cache={id(c):{a:[slope(c.subset(a).rows,a,j) for j in (0,1)] for a in (0,1) if len(c.subset(a).rows)>=10} for cs in groups.values() for c in cs}
    for _ in range(n):
        session_vectors=[]
        for name in rng.choices(names,k=len(names)):
            selected=rng.choices(groups[name],k=len(groups[name]));axes={}
            for a in (0,1):
                vv=[cache[id(c)][a] for c in selected if a in cache[id(c)]]
                if vv:axes[a]=[st.mean(v[j] for v in vv) for j in (0,1)]
            session_vectors.append(axes)
        if not all(any(a in v for v in session_vectors) for a in (0,1)):skipped+=1;continue
        for a in (0,1):
            for j in (0,1):values[2*j+a].append(st.mean(v[a][j] for v in session_vectors if a in v))
    return dict(draws=n,unidentified_draws=skipped,intervals=[[quantile(v,.025),quantile(v,.975)] for v in values])

def pooled(captures,balanced=False):
    aa=ab=bb=0.;ax=[0.,0.];bx=[0.,0.]
    cs=[c for c in captures if not c.stationary and c.context_ok and c.rows];counts=collections.Counter(c.session for c in cs)
    for c in cs:
        w=1/(counts[c.session]*len(c.rows)) if balanced else 1
        for r in c.rows:
            a,b=r['delta_roll_rad'],r['delta_pitch_rad'];aa+=w*a*a;ab+=w*a*b;bb+=w*b*b
            for j,key in enumerate(('corrected_x','corrected_y')):ax[j]+=w*a*r[key];bx[j]+=w*b*r[key]
    det=aa*bb-ab*ab
    return [(ax[j]*bb-bx[j]*ab)/det if a==0 else (bx[j]*aa-ax[j]*ab)/det for j in (0,1) for a in (0,1)] if det>0 else [None]*4

def lag_rows(c,lag_ms,common=True):
    rows=c.rows;times=[r['timestamp_us']-r['flow_dt_s']*500000 for r in rows];result=[]
    def at(t,phase):
        pos=bisect.bisect_left(times,t)
        if pos==0 or pos>=len(times) or times[pos]-times[pos-1]>120000:return None
        left,right=rows[pos-1],rows[pos]
        if c.mode=='SEGMENTED' and (left.get('phase')!=phase or right.get('phase')!=phase):return None
        alpha=(t-times[pos-1])/(times[pos]-times[pos-1])
        return [(1-alpha)*left[k]/left['flow_dt_s']+alpha*right[k]/right['flow_dt_s'] for k in ('delta_roll_rad','delta_pitch_rad')]
    for r,t in zip(rows,times):
        if common and any(at(t-l*1000,r.get('phase')) is None for l in range(-80,81,10)):continue
        v=at(t-lag_ms*1000,r.get('phase'))
        if v is None:continue
        q=dict(r);q['delta_roll_rad'],q['delta_pitch_rad']=[x*r['flow_dt_s'] for x in v];result.append(q)
    return result

def latency(captures):
    cs=[c for c in captures if c.complete and not c.stationary and c.mode=='NORMAL'];sweep=[]
    for lag in range(-80,81,10):
        fits=[]
        for c in cs:
            rows=lag_rows(c,lag);f=fit(rows);m=metrics(rows,f['k']);fits.append(dict(session=c.session,capture=c.id,k=f['k'],**m))
        per={s:st.mean(st.mean(v['R2']) for v in fits if v['session']==s and None not in v['R2']) for s in sorted(set(v['session'] for v in fits))}
        sweep.append(dict(lag_ms=lag,score=st.mean(per.values()) if per else None,per_session=per,captures=fits))
    valid=[s for s in sweep if s['score'] is not None];best=max(valid,key=lambda s:s['score']) if valid else None
    cross=[]
    for lag in sorted({0,best['lag_ms']} if best else {0}):
        shifted=[dataclasses.replace(c,rows=lag_rows(c,lag)) for c in cs]
        for name in sorted(set(c.session for c in shifted)):
            k=pooled([c for c in shifted if c.session!=name],True)
            cross.append(dict(lag_ms=lag,held_session=name,k=k,results=[evaluation(c,k) for c in shifted if c.session==name]))
    return dict(convention='positive lag uses earlier gyro; interval-center average-rate interpolation, common support; lag selected on training sessions, CV diagnostic is not nested independent lag selection',zero=next(s for s in sweep if s['lag_ms']==0),best=best,sweep=sweep,session_transfer=cross)

def inventory(c):
    aa=sum(v['delta_roll_rad']**2 for v in c.rows);bb=sum(v['delta_pitch_rad']**2 for v in c.rows);ab=sum(v['delta_roll_rad']*v['delta_pitch_rad'] for v in c.rows)
    return dict(session=c.session,capture=c.id,mode=c.mode,first=c.raw[0].values.get('timestamp_us'),last=c.raw[-1].values.get('timestamp_us'),sequence_first=c.raw[0].values.get('sequence'),sequence_last=c.raw[-1].values.get('sequence'),raw=len(c.raw),valid=len(c.rows),excluded=c.rejected,complete=c.complete,stationary=c.stationary,context_ok=c.context_ok,excitation=c.rms,condition=condition(aa,ab,bb),roll_rows=len(c.subset(0).rows),pitch_rows=len(c.subset(1).rows),usable_roll=len(c.subset(0).rows)>=10 and not c.stationary,usable_pitch=len(c.subset(1).rows)>=10 and not c.stationary,correction_disagreements=c.correction_errors,correction_max_error=c.correction_max,full_fit_check=c.firmware_check)
def outliers(c,k):
    magnitudes=[math.hypot(r['corrected_x'],r['corrected_y']) for r in c.rows];result=dict(session=c.session,capture=c.id,magnitude=describe(magnitudes),residual=[])
    for j,key in enumerate(('corrected_x','corrected_y')):
        e=[r[key]-k[j*2]*r['delta_roll_rad']-k[j*2+1]*r['delta_pitch_rad'] for r in c.rows]
        if not e:continue
        med=st.median(e);mad=st.median(abs(v-med) for v in e);limit=max(1,6*1.4826*mad)
        result['residual'].append(dict(median=med,MAD=mad,threshold=limit,outliers=sum(abs(v-med)>limit for v in e),n=len(e)))
    return result

def run(paths,holdout_prefix='03_',draws=400):
    sessions=[parse_text(p.read_text(encoding='utf-8-sig',errors='replace'),p.name) for p in paths]
    train=[c for s in sessions if not s.name.startswith(holdout_prefix) for c in s.captures]
    hold=[c for s in sessions if s.name.startswith(holdout_prefix) for c in s.captures]
    k,by_session=estimate(train);robust,robust_sessions=estimate(train,True)
    report=dict(method_version=1,holdout_prefix=holdout_prefix,inputs=[str(p) for p in paths],sessions=[dict(name=s.name,builds=s.builds,sha256=s.sha256,validations=s.validations,raw_rows=s.raw_count,captures=len(s.captures),complete=sum(c.complete for c in s.captures),incomplete=sum(not c.complete for c in s.captures),summary_only=s.summary_only,duplicate_raw_blocks=s.duplicates) for s in sessions],captures=[inventory(c) for s in sessions for c in s.captures],candidate=k,robust=robust,session_columns=by_session,robust_session_columns=robust_sessions,bootstrap=bootstrap(train,draws),pooled_full_2x2=pooled(train),balanced_full_2x2=pooled(train,True),LOCO=cv(train),LOSO=cv(train,True),latency=latency(train),outliers=[outliers(c,k) for c in train if not c.stationary],sensitivity=[dict(ratio=r,floor=f,k=estimate(train,ratio=r,floor=f)[0]) for r in (.1,.2,.3) for f in (.001,.002,.004)],stationary=[dict(session=c.session,capture=c.id,raw_stats={key:describe([r.values.get(key,0) for r in c.raw]) for key in ('raw_x','raw_y','corrected_x','corrected_y')}) for c in train if c.stationary])
    report['coefficient_dispersion']={KEYS[j*2+a]:describe([axes[a][j] for axes in by_session.values() if a in axes]) for j in (0,1) for a in (0,1)}
    report['training_distributions']={key:describe([abs(r[key]) for c in train if not c.stationary for r in c.rows]) for key in ('delta_roll_rad','delta_pitch_rad')}
    # Final held-out session is evaluated only here; never fed back into estimator.
    report['historical_holdout']=[evaluation(c,k) for c in hold if c.complete and not c.stationary]
    report['holdout_pass']=all(all(v is not None and v>=.8 for v in m['whole']['R2']) for m in report['historical_holdout']) if report['historical_holdout'] else False
    return report

def main():
    ap=argparse.ArgumentParser(description=__doc__);ap.add_argument('directory',type=Path);ap.add_argument('--output',type=Path,required=True);ap.add_argument('--bootstrap',type=int,default=400);args=ap.parse_args()
    paths=sorted((args.directory/'primary').glob('*.txt'));report=run(paths,draws=args.bootstrap)
    args.output.write_text(json.dumps(report,indent=2,allow_nan=True),encoding='utf-8')
    print(json.dumps({k:report[k] for k in ('candidate','robust','session_columns','bootstrap','holdout_pass')},indent=2))
if __name__=='__main__':main()
