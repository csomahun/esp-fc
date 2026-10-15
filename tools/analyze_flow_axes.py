#!/usr/bin/env python3
"""Read-only ESP-FC FLOW Blackbox analysis; missing signals stay unavailable."""
import argparse
import csv
import io
import math
import statistics as st
from pathlib import Path


def read_csv(path):
    lines = Path(path).read_text(encoding='utf-8-sig', errors='replace').splitlines()
    metadata = {}
    for i, line in enumerate(lines):
        fields = [v.strip().strip('"') for v in next(csv.reader([line]))]
        if 'time' in fields and ('loopIteration' in fields or 'debug[0]' in fields):
            reader = csv.DictReader(io.StringIO('\n'.join(lines[i:])), skipinitialspace=True)
            rows = []
            for row in reader:
                out = {}
                for key, value in row.items():
                    if key is None:
                        continue
                    try:
                        n = float(value)
                        if math.isfinite(n):
                            out[key.strip()] = n
                    except (TypeError, ValueError):
                        pass
                if 'time' in out:
                    rows.append(out)
            return metadata, rows
        if len(fields) > 1:
            metadata[fields[0].rstrip(':')] = ','.join(fields[1:])
    raise ValueError('No Blackbox CSV time/header row found')


def stats(values):
    if not values:
        return 'UNAVAILABLE'
    med = st.median(values)
    mad = st.median(abs(x-med) for x in values)
    delta = [b-a for a,b in zip(values, values[1:])]
    rms = lambda x: math.sqrt(st.fmean(v*v for v in x)) if x else 0
    return (f'n={len(values)} mean={st.fmean(values):.6g} stddev={st.pstdev(values):.6g} '
            f'median={med:.6g} MAD={mad:.6g} min={min(values):.6g} max={max(values):.6g} '
            f'RMS={rms(values):.6g} delta_RMS={rms(delta):.6g} '
            f'outliers_MAD={sum(abs(x-med)>max(1e-9,6*1.4826*mad) for x in values)}')


def correlation(pairs):
    if len(pairs)<5:
        return None
    x,y=zip(*pairs); mx,my=st.fmean(x),st.fmean(y)
    xx=sum((v-mx)**2 for v in x); yy=sum((v-my)**2 for v in y)
    return sum((a-mx)*(b-my) for a,b in pairs)/math.sqrt(xx*yy) if xx*yy>0 else None


def decode(rows, mode, velocity_pi=False):
    out=[]
    for row in rows:
        r=dict(row)
        d=[row.get(f'debug[{i}]') for i in range(8)]
        if any(v is None for v in d):
            out.append(r);continue
        if mode==74:
            for name,value in zip(('raw_x','raw_y','corrected_x','corrected_y','rotation_x','rotation_y','translation_x','translation_y'),d):
                if abs(value)<32767:
                    r[name]=value
        elif mode==73:
            flags=int(d[7])&65535
            r['estimator_valid']=bool(flags&1);r['height_valid']=bool(flags&4)
            r['gyro_coverage_valid']=bool(flags&16);r['rejection_code']=(flags>>7)&63
            r['rotation_valid']=bool(flags&2)
            # Stale/historical channels are not accepted as current velocities.
            if flags&1:
                r['velocity_right']=d[2]/1000;r['velocity_forward']=d[3]/1000
            if flags&2:
                r['translation_x']=d[0];r['translation_y']=d[1]
            if flags&16:
                r['integrated_roll']=d[4]/10000;r['integrated_pitch']=d[5]/10000
            if flags&4:r['height_m']=d[6]/1000
        elif mode==70:
            status=int(d[6])&65535; limits=int(d[7])&65535
            r['roll_correction']=d[2]/1000;r['pitch_correction']=d[3]/1000
            r['roll_saturated']=bool(limits&1);r['pitch_saturated']=bool(limits&2)
            r['roll_active']=bool(status&1);r['pitch_active']=bool(status&2)
            r['pilot_override']=((limits>>3)&63)==11 or ((limits>>9)&63)==11
            if velocity_pi or status&4:
                if status&256:
                    r['velocity_right']=d[0]/1000;r['velocity_forward']=d[1]/1000
        for axis in range(3):
            name=f'gyroADC[{axis}]'
            if out and name in r and name in out[-1]:
                r[f'gyro_delta_abs[{axis}]']=abs(r[name]-out[-1][name])
        out.append(r)
    return out


def report(rows,mode,velocity_pi=False):
    data=decode(rows,mode,velocity_pi)
    if not data:return 'No data rows'
    times=[r['time'] for r in data]; dt=[(b-a)*1e-6 for a,b in zip(times,times[1:]) if b>a]
    result=[f'mode={mode} rows={len(data)} duration_s={(times[-1]-times[0])*1e-6:.6g}',
            f'Blackbox logged row rate_hz={1/st.fmean(dt) if dt else 0:.6g}',
            'Logged row dt_s: '+stats(dt),
            'FLOW physical frame rate/jitter: UNAVAILABLE from held debug snapshots; use flow_quality_status.',
            'Statistics below are logged-row weighted, not independent optical-frame samples.',
            'Translation is a motion signal, NOT automatically a noise residual. Use labelled stationary captures.',
            'Mode74 has no validity channel: raw/translation values alone cannot prove calibration or freshness.']
    signals=['raw_x','raw_y','corrected_x','corrected_y','rotation_x','rotation_y','translation_x','translation_y',
             'velocity_right','velocity_forward','roll_correction','pitch_correction','height_m']
    for key in signals:result.append(key+': '+stats([r[key] for r in data if key in r]))
    for key in ['estimator_valid','height_valid','gyro_coverage_valid','roll_active','pitch_active','roll_saturated','pitch_saturated','pilot_override']:
        vals=[r[key] for r in data if key in r]
        result.append(key+': '+(f'{100*st.fmean(vals):.3f}% of logged rows' if vals else 'UNAVAILABLE'))
    codes={}
    for r in data:
        if 'rejection_code' in r:
            code=int(r['rejection_code']);codes[code]=codes.get(code,0)+1
    result.append(f'rejection_codes_logged_rows={codes or "UNAVAILABLE"}')
    for axis in ['x','y']:
        signal='translation_'+axis
        for other in ['rotation_'+axis,'integrated_roll','integrated_pitch','gyro_delta_abs[0]','gyro_delta_abs[1]',
                      'rcCommand[3]','motor[0]','motor[1]','motor[2]','motor[3]','attitude[0]','attitude[1]','height_m']:
            pairs=[(abs(r[signal]),r[other]) for r in data if signal in r and other in r]
            value=correlation(pairs)
            result.append(f'corr(abs({signal}),{other})={value:.5f}' if value is not None else f'corr({signal},{other})=UNAVAILABLE')
    result.extend(['Gyro delta is only a row-rate-dependent vibration proxy, not a calibrated vibration spectrum.',
                   'Height/flow timestamp offset: UNAVAILABLE in these eight-channel modes; use flow_axis_trace.',
                   'Gyro interval boundaries: UNAVAILABLE in these eight-channel modes; use flow_axis_trace.',
                   'X/Y scale, forward/backward and left/right asymmetry: require labelled known-distance captures; UNAVAILABLE from flight motion alone.',
                   'Root-cause assessment: mapping/scale/rotation/timing/optics/vibration remain distinct hypotheses.',
                   'Correlation cannot establish which motor or sensor caused the departure; no automatic gain/sign recommendation.',
                   'Y/Pitch issue is NOT established fixed by this report.'])
    return '\n'.join(result)


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('csv');p.add_argument('--mode',type=int,choices=[70,73,74]);p.add_argument('--velocity-pi',action='store_true')
    p.add_argument('--plot',help='Optional PNG output path; requires matplotlib')
    args=p.parse_args();metadata,rows=read_csv(args.csv)
    mode=args.mode
    if mode is None:
        value=metadata.get('debug_mode',metadata.get('debugMode',''))
        names={'FLOW_HOLD':70,'FLOW_ESTIMATOR':73,'FLOW_CALIBRATION':74}
        mode=names.get(value)
        if mode is None:
            try:mode=int(value)
            except ValueError:p.error('Specify --mode 70,73,74; no reliable debug mode metadata')
        if mode not in (70,73,74):p.error('Unsupported debug mode; do not reinterpret unknown channels')
    print(report(rows,mode,args.velocity_pi))
    if args.plot:
        import matplotlib.pyplot as plt
        data=decode(rows,mode,args.velocity_pi)
        fig,axes=plt.subplots(6,1,figsize=(12,14),sharex=True)
        groups=[('raw_x','raw_y'),('translation_x','translation_y'),('velocity_right','velocity_forward'),('roll_correction','pitch_correction'),('height_m',),('rcCommand[3]',)]
        origin=data[0]['time'] if data else 0
        for ax,keys in zip(axes,groups):
            for key in keys:
                pts=[((r['time']-origin)*1e-6,r[key]) for r in data if key in r]
                if pts:ax.plot(*zip(*pts),label=key)
            ax.set_ylabel('/'.join(keys));ax.grid(True)
            if ax.lines:ax.legend()
        axes[-1].set_xlabel('log seconds');fig.tight_layout();fig.savefig(args.plot)

if __name__=='__main__':main()
