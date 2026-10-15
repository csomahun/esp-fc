"""Nested session-held-out timing/model diagnostics; no firmware configuration writes.
Reconstruct shifted windows from logged interval-average gyro rates, not row shifts.
This cannot reconstruct physical exposure timing or missing intra-interval gyro data.
"""
import argparse, bisect, dataclasses, json, math, statistics as st
from pathlib import Path
import analyze_flow_rotation_batch as b

LAGS=tuple(range(0,81,10))
MODELS=('full','diagonal','huber')
HYPOTHESES=('current','previous_interval','advanced_interval','endpoint_as_center','midpoint_label_only')

def integrate(rows,start,end):
    """Piecewise constant average rates; reject every uncovered portion."""
    cursor=start;value=[0.,0.]
    for r in rows:
        a=r['timestamp_us']-r['flow_dt_s']*1e6;e=r['timestamp_us']
        if e<=cursor:continue
        if a>cursor+2:return None
        stop=min(e,end)
        if stop>cursor:
            for j,key in enumerate(('delta_roll_rad','delta_pitch_rad')):value[j]+=r[key]*(stop-cursor)/(e-a)
            cursor=stop
        if cursor>=end-1e-5:return value
    return None

def shifted(c,hyp):
    result={}
    for i,r in enumerate(c.rows):
        end=r['timestamp_us'];dt=r['flow_dt_s']*1e6;start=end-dt
        if isinstance(hyp,int):start-=hyp*1000;end-=hyp*1000
        elif hyp=='previous_interval':
            if i==0 or abs(c.rows[i-1]['timestamp_us']-start)>2:continue
            end=c.rows[i-1]['timestamp_us'];start=end-c.rows[i-1]['flow_dt_s']*1e6
        elif hyp=='advanced_interval':
            if i+1==len(c.rows):continue
            nextrow=c.rows[i+1];start=nextrow['timestamp_us']-nextrow['flow_dt_s']*1e6;end=nextrow['timestamp_us']
            if abs(start-r['timestamp_us'])>2:continue
        elif hyp=='endpoint_as_center':start-=dt/2;end-=dt/2
        value=integrate(c.rows,start,end)
        if value is None:continue
        q=dict(r);q['delta_roll_rad'],q['delta_pitch_rad']=value
        result[i]=q
    return result

def fit_model(captures,model):
    counts={s:sum(c.session==s for c in captures) for s in {c.session for c in captures}}
    rows=[(r,1/(counts[c.session]*len(c.rows))) for c in captures if c.rows for r in c.rows]
    k=[]
    for out,key in enumerate(('corrected_x','corrected_y')):
        weights=[w for _,w in rows];beta=[0.,0.]
        for it in range(30 if model=='huber' else 1):
            aa=ab=bb=ay=by=0.
            for (r,_),w in zip(rows,weights):
                a=r['delta_roll_rad'];p=r['delta_pitch_rad'];y=r[key]
                aa+=w*a*a;ab+=w*a*p;bb+=w*p*p;ay+=w*a*y;by+=w*p*y
            det=aa*bb-ab*ab
            if model=='diagonal':new=[ay/aa,0] if out==0 and aa>0 else [0,by/bb] if out==1 and bb>0 else [None,None]
            else:new=[(ay*bb-by*ab)/det,(by*aa-ay*ab)/det] if det>1e-20 else [None,None]
            if None in new:return [None]*4
            delta=max(abs(a-p) for a,p in zip(new,beta));beta=new
            if model!='huber' or (it and delta<1e-6):break
            residual=[r[key]-beta[0]*r['delta_roll_rad']-beta[1]*r['delta_pitch_rad'] for r,_ in rows]
            median=st.median(residual);scale=max(1e-9,1.4826*st.median(abs(e-median) for e in residual))
            weights=[w*min(1,1.345*scale/max(abs(e),1e-12)) for (_,w),e in zip(rows,residual)]
        k.extend(beta)
    return k

def score(results):
    by={}
    for v in results:
        vals=v['whole']['R2']
        if None not in vals:by.setdefault(v['session'],[]).append(st.mean(vals))
    return st.mean(st.mean(v) for v in by.values()) if by else -math.inf

def prepare(captures):
    hypotheses=list(LAGS)+list(HYPOTHESES);cache={h:[] for h in hypotheses};support=[]
    for c in captures:
        variants={h:shifted(c,h) for h in hypotheses}
        common=set.intersection(*(set(v) for v in variants.values()))
        support.append(dict(session=c.session,capture=c.id,original=len(c.rows),common=len(common)))
        for h in hypotheses:cache[h].append(dataclasses.replace(c,rows=[variants[h][i] for i in sorted(common)]))
    return cache,support

def nested(cache):
    names=sorted({c.session for c in cache[0]});out=[]
    for held in names:
        for model in MODELS:
            inner=[]
            for lag in LAGS:
                train=[c for c in cache[lag] if c.session!=held];validation=[]
                # Inner leave-one-capture-out, with no outer-session access.
                for c in train:
                    k=fit_model([v for v in train if (v.session,v.id)!=(c.session,c.id)],model)
                    validation.append(b.evaluation(c,k))
                inner.append(dict(lag_ms=lag,score=score(validation)))
            selected=max(inner,key=lambda v:v['score'])['lag_ms'];evaluations={}
            for lag in sorted({0,selected}):
                k=fit_model([c for c in cache[lag] if c.session!=held],model)
                vals=[b.evaluation(c,k) for c in cache[lag] if c.session==held]
                evaluations[str(lag)]=dict(k=k,score=score(vals),results=vals)
            out.append(dict(held=held,model=model,selected_lag_ms=selected,inner=inner,evaluations=evaluations,improvement=evaluations[str(selected)]['score']-evaluations['0']['score']))
    return out

def run(paths):
    sessions=[b.parse_text(p.read_text(encoding='utf-8-sig',errors='replace'),p.name) for p in paths]
    cs=[c for s in sessions for c in s.captures if c.mode=='NORMAL' and c.complete and not c.stationary and c.context_ok]
    cache,support=prepare(cs);hyp=[]
    for h in HYPOTHESES:
        for model in MODELS:
            folds=[]
            for s in sorted({c.session for c in cs}):
                k=fit_model([c for c in cache[h] if c.session!=s],model)
                vals=[b.evaluation(c,k) for c in cache[h] if c.session==s]
                folds.append(dict(held=s,k=k,score=score(vals),results=vals))
            hyp.append(dict(hypothesis=h,model=model,score=st.mean(f['score'] for f in folds),folds=folds,k=fit_model(cache[h],model)))
    return dict(method='nested outer session / inner capture CV; all three complete normal sessions; prior holdout is now explicitly reused',lag_grid_ms=LAGS,support=support,nested=nested(cache),hypotheses=hyp,matrices={str(lag):{m:fit_model(cache[lag],m) for m in MODELS} for lag in LAGS},status='TIMING_MODEL_PROVISIONAL',matrix_status='ROTATION_MATRIX_PROVISIONAL')

if __name__=='__main__':
    ap=argparse.ArgumentParser(description=__doc__);ap.add_argument('directory',type=Path);ap.add_argument('--output',type=Path,required=True);a=ap.parse_args()
    result=run(sorted((a.directory/'primary').glob('*.txt')));a.output.write_text(json.dumps(result,indent=2),encoding='utf-8')
    for v in result['nested']:print(v['held'][:2],v['model'],v['selected_lag_ms'],v['improvement'])
