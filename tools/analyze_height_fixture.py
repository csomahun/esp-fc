"""Recorded-data-only FLOW smoothing analysis; never invents missing IMU inputs."""
import argparse, csv, hashlib, json, math, statistics
from pathlib import Path

WINDOWS = {"low": (0, 2.8), "high": (4.6, 7.3), "return": (8.6, 9.9)}

def read_capture(path):
    data = Path(path).read_bytes()
    rows = []
    for line in data.decode("utf-8-sig").splitlines():
        if line.startswith("HEIGHT,"):
            row = {k: float(v) for k, v in (part.split("=", 1) for part in line.split(",")[1:])}
            rows.append(row)
    if not rows or any(r["valid"] != 1 for r in rows):
        raise ValueError("Capture missing or contains invalid HEIGHT rows")
    first = int(rows[0]["timestamp_us"])
    for r in rows:
        r["t"] = ((int(r["timestamp_us"]) - first) & 0xffffffff) / 1e6
    if any(b["t"] <= a["t"] for a, b in zip(rows, rows[1:])):
        raise ValueError("Timestamps must increase")
    return rows, hashlib.sha256(data).hexdigest()

def smooth(rows, tau=.4):
    history = [rows[0]["height_m"]] * 3
    filtered = pt1_only = history[0]
    last = rows[0]["t"]
    for i, r in enumerate(rows):
        history[i % 3] = r["height_m"]
        median = sorted(history)[1]
        dt = r["t"] - last
        a = dt / (tau + dt)
        filtered += a * (median - filtered)
        pt1_only += a * (r["height_m"] - pt1_only)
        r.update(median_m_replay=median, flow_m_replay=filtered, pt1_only_m=pt1_only)
        last = r["t"]

def crossing(rows, key, level, begin, end, up):
    for a,b in zip(rows,rows[1:]):
        va,vb=a[key],b[key]
        if (va < level <= vb) if up else (va > level >= vb):
            t=a["t"]+(level-va)/(vb-va)*(b["t"]-a["t"])
            if begin <= t <= end: return t
    return None

def metrics(rows, key, trim=0):
    means={name:statistics.mean(r[key] for r in rows if lo+trim-0.0002 <= r["t"] <= hi-trim+0.0002) for name,(lo,hi) in WINDOWS.items()}
    values=[r[key] for r in rows]
    midpoint=(means["low"]+means["high"])/2
    rise=crossing(rows,key,midpoint,2.8,7.3,True)
    fall=crossing(rows,key,midpoint,max(rows,key=lambda r:r[key])["t"],9.9002,False)
    peak=max(r[key] for r in rows if 2.9<=r["t"]<=7.3)
    return dict(plateau_means_m=means,low_to_high_m=means["high"]-means["low"],high_to_return_m=means["return"]-means["high"],peak_m=max(values),up_transition_peak_m=max(r[key] for r in rows if 2.9<=r["t"]<=4.6),up_through_high_peak_m=peak,overshoot_above_measured_high_m=peak-means["high"],overshoot_above_nominal_0_50_m=peak-.5,return_error_m=means["return"]-means["low"],minimum_relative_m=min(values),midpoint_m=midpoint,rise_crossing_s=rise,fall_crossing_s=fall,rise_from_motion_start_s=None if rise is None else rise-2.9,fall_from_motion_start_s=None if fall is None else fall-7.4)

def analyze(path, tau=.4, offset=None):
    rows,sha=read_capture(path);smooth(rows,tau)
    keys={"recorded_raw":"height_m","median_only":"median_m_replay","pt1_only":"pt1_only_m","median_plus_pt1":"flow_m_replay"}
    results={label:metrics(rows,key) for label,key in keys.items()}
    # A COMMON observed midpoint isolates filter delay, not physical travel delay.
    level=results["recorded_raw"]["midpoint_m"]
    crossings={label:{"rise":crossing(rows,key,level,2.8,7.3,True),"fall":crossing(rows,key,level,max(rows,key=lambda r:r[key])["t"],9.9002,False)} for label,key in keys.items()}
    delays={label:{direction:None if c[direction] is None or crossings["recorded_raw"][direction] is None else c[direction]-crossings["recorded_raw"][direction] for direction in ("rise","fall")} for label,c in crossings.items()}
    report=dict(fixture_sha256=sha,samples=len(rows),duration_s=rows[-1]["t"],tau_s=tau,initialization="All three median entries and PT1 seeded with first recorded fused height; actual prior history unavailable",rate_hz=(len(rows)-1)/rows[-1]["t"],scope="10 Hz recorded fused-height postprocessing only; NOT native-rate observer or damping replay",results=results,common_midpoint_filter_delay_s=delays,trimmed_plateau_sensitivity={str(trim):{label:metrics(rows,key,trim)["plateau_means_m"] for label,key in keys.items()} for trim in (.2,.3)},max_abs_recorded_velocity_mps=max(abs(r["vertical_velocity_mps"]) for r in rows),return_mean_recorded_velocity_mps=statistics.mean(r["vertical_velocity_mps"] for r in rows if 8.6<=r["t"]<=9.9002),camera_offset_m=offset,camera_min_m=None if offset is None else min(r["flow_m_replay"] for r in rows)+offset,stationary_detection_time="unavailable: decisions and gyro not recorded")
    return rows,report

def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument("capture");p.add_argument("--output",required=True);p.add_argument("--csv");p.add_argument("--camera-offset",type=float);a=p.parse_args()
    rows,report=analyze(a.capture,offset=a.camera_offset)
    Path(a.output).write_text(json.dumps(report,indent=2)+"\n")
    if a.csv:
        with open(a.csv,"w",newline="") as f:
            w=csv.DictWriter(f,fieldnames=list(rows[0]));w.writeheader();w.writerows(rows)
    print(json.dumps(report,indent=2))
if __name__=="__main__":main()
