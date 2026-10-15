"""Read-only scale audit. Diagnostic fits are never firmware recommendations."""
import argparse, hashlib, json, math, statistics as st
from pathlib import Path
from analyze_flow_rotation_bench import parse, metrics, MODELS

def summary(v,h):
    v=sorted(v);m=st.median(v);cut=len(v)//10;t=v[cut:len(v)-cut] if cut else v
    q=lambda p:v[int((len(v)-1)*p)]
    return dict(n=len(v),median=m,trimmed_mean=st.mean(t),trim_each_tail=cut,MAD=st.median(abs(x-m) for x in v),p10=q(.1),p90=q(.9),minimum=min(v),maximum=max(v),positive=sum(x>0 for x in v),negative=sum(x<0 for x in v),zero=sum(x==0 for x in v),historical_over_median=h/m if m else None,historical_over_trimmed_mean=h/st.mean(t) if st.mean(t) else None)

def fit(trials):
    aa=ab=bb=0.;ay=[0.,0.];by=[0.,0.]
    for trial in trials:
        rows=trial['rows']
        for r in rows:
            a,b=r['delta_roll'],r['delta_pitch'];w=1/len(rows)
            aa+=w*a*a;ab+=w*a*b;bb+=w*b*b
            for j,key in enumerate(('corrected_x','corrected_y')):ay[j]+=w*a*r[key];by[j]+=w*b*r[key]
    det=aa*bb-ab*ab
    if det<=1e-15:raise ValueError('unidentified fit')
    return [v for j in range(2) for v in ((ay[j]*bb-by[j]*ab)/det,(by[j]*aa-ay[j]*ab)/det)]

def analyze(directory):
    trials=[];pool={'ROLL':[],'PITCH':[]}
    for axis in pool:
        for i in (1,2):
            path=Path(directory)/f'{axis.lower()}{i}.txt';raw=path.read_bytes();rows,excluded=parse(raw.decode('utf-8-sig'))
            key,other,out,h=('delta_roll','delta_pitch','corrected_x',-9192.99) if axis=='ROLL' else ('delta_pitch','delta_roll','corrected_y',9369.13)
            selected=[r for r in rows if abs(r[key])>=.002 and abs(r[key])>=3*abs(r[other])]
            ratios=[r[out]/r[key] for r in selected];pool[axis]+=ratios
            trials.append(dict(name=path.name,axis=axis,sha256=hashlib.sha256(raw).hexdigest(),excluded=excluded,valid_rows=len(rows),rows=selected,effective=summary(ratios,h),dt_us=summary([r['flow_dt_us'] for r in selected],40000),historical=metrics(selected,axis,MODELS['FULL']),runtime_max_residual_error=max(max(abs(r['corrected_x']-r['rX']-r['tX']),abs(r['corrected_y']-r['rY']-r['tY'])) for r in selected)))
    held=[]
    for i,t in enumerate(trials):
        k=fit(trials[:i]+trials[i+1:]);held.append(dict(held=t['name'],k=k,result=metrics(t['rows'],t['axis'],k)))
    return dict(method='valid rows, dominance 3:1, >=.002 rad; 10% floor(n/10) trim each tail; pooled row-weighted; refit equal trial weight no intercept, no lag',pooled={a:summary(v,-9192.99 if a=='ROLL' else 9369.13) for a,v in pool.items()},trials=[{k:v for k,v in t.items() if k!='rows'} for t in trials],held_trials=held,diagnostic_all_data_k=fit(trials),classification='STILL_UNEXPLAINED',proven_scale_conversion=None)
if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('directory');p.add_argument('--output',required=True);a=p.parse_args();Path(a.output).write_text(json.dumps(analyze(a.directory),indent=2,allow_nan=False)+'\n',encoding='utf-8')
