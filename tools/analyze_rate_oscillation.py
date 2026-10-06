"""Read-only short-window rate analysis. Lags are correlations, NOT ESC latency."""
import argparse
import math
import statistics as st
from pathlib import Path
from review_oct03_logs import read

p = argparse.ArgumentParser()
p.add_argument('csv', type=Path)
p.add_argument('--start', type=float, required=True)
p.add_argument('--end', type=float, required=True)
a = p.parse_args()
meta, rows = read(a.csv)
t0 = rows[0]['time']
rows = [r for r in rows if a.start <= (r['time']-t0)/1e6 <= a.end]
if len(rows) < 10:
    raise SystemExit('Too few rows')
print(a.csv.name, 'window', a.start, a.end, 'rows', len(rows))
for axis in (0, 1):
    bins = {}
    for r in rows:
        bins.setdefault(int(((r['time']-t0)/1e6-a.start)/.01), []).append(r)
    if sorted(bins) != list(range(max(bins)+1)):
        raise SystemExit('Missing 10 ms bins; do not infer uniform-time lag')
    g = [st.mean(r[f'gyroADC[{axis}]'] for r in rs) for _, rs in sorted(bins.items())]
    u = [st.mean(sum(r[f'axis{x}[{axis}]'] for x in ('P','I','D','F')) for r in rs) for _, rs in sorted(bins.items())]
    candidates = [i for i in range(2,len(g)-2) if g[i] == max(g[i-2:i+3]) and g[i] > 15]
    peaks = []
    for i in sorted(candidates, key=lambda i:g[i], reverse=True):
        if all(abs(i-j)>=15 for j in peaks): peaks.append(i)
    peaks.sort()
    periods = [(j-i)*.01 for i,j in zip(peaks,peaks[1:])]
    def corr(x,y):
        mx,my=st.mean(x),st.mean(y)
        den=math.sqrt(sum((v-mx)**2 for v in x)*sum((v-my)**2 for v in y))
        return sum((v-mx)*(w-my) for v,w in zip(x,y))/den if den else 0
    lags=[(corr(u[:-k] if k else u,g[k:]), k*10) for k in range(min(21,len(g)//2))]
    oppose=sum(r[f'axisP[{axis}]']*sum(r[f'axis{x}[{axis}]'] for x in ('P','I','D','F'))<0 for r in rows)/len(rows)
    print('axis',axis,'positive_peak_times_s',[round(a.start+i*.01,3) for i in peaks],
          'periods_s',periods,'best_positive_correlation_and_lag_ms',max(lags),
          'recorded_row_fraction_sum_opposes_P',round(oppose,4))
