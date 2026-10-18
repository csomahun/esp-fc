"""Read one propeller-off flow_rot_capture terminal log; write a JSON report.
This tool never connects to hardware or proposes/applies firmware settings.
"""
import argparse
from collections import Counter
import json
import math
from pathlib import Path


def moments(values):
    n = len(values)
    if not n:
        return {"count": 0, "mean": None, "stddev": None, "rms": None}
    mean = sum(values) / n
    return {"count": n, "mean": mean,
            "stddev": math.sqrt(sum((v - mean)**2 for v in values) / n),
            "rms": math.sqrt(sum(v*v for v in values) / n)}


def fit(rows, field):
    n = len(rows)
    if n < 3:
        return {"count": n, "slope": None, "intercept": None, "correlation": None, "r2": None}
    x = [r["delta_yaw_rad"] for r in rows]
    y = [r[field] for r in rows]
    mx, my = sum(x)/n, sum(y)/n
    xx = sum((v-mx)**2 for v in x)
    yy = sum((v-my)**2 for v in y)
    xy = sum((a-mx)*(b-my) for a, b in zip(x, y))
    if xx < 1e-15 or yy < 1e-15:
        return {"count": n, "slope": None, "intercept": None, "correlation": None, "r2": None,
                "reason": "insufficient_predictor_or_response_variance"}
    a = xy / xx
    residual = sum((b - (a*v + my-a*mx))**2 for v, b in zip(x, y))
    return {"count": n, "slope": a, "intercept": my-a*mx,
            "correlation": xy / math.sqrt(xx*yy), "r2": 1-residual/yy}


def analyze(text, max_tilt=.174533, max_rp_delta=.003, still_rate=.05, excite_rate=.2):
    rows, rejected, summary_lines = [], Counter(), []
    seen = set()
    parsed = 0
    required = ["timestamp_us", "sequence", "flow_dt_s", "flow_timing_valid",
                "gyro_timing_valid", "calibration_valid", "yaw_integration_valid",
                "gyro_yaw_rad_s", "delta_yaw_rad", "delta_roll_rad", "delta_pitch_rad",
                "attitude_roll_rad", "attitude_pitch_rad", "corrected_x", "corrected_y",
                "diag_translational_x", "diag_translational_y", "diag_rotation_valid",
                "rotation_comp_enabled"]
    all_sequences = []
    for line in text.splitlines():
        if any(prefix in line for prefix in ("FLOWROT SUMMARY", "FLOWROT FIT", "FLOWROT YAW_COVERAGE")):
            summary_lines.append(line.strip())
        where = line.find("FLOWROT,")
        if where < 0:
            continue
        parsed += 1
        try:
            row = {k: float(v) for k, v in (part.split("=", 1) for part in line[where+8:].split(","))}
            if any(k not in row or not math.isfinite(row[k]) for k in required):
                raise ValueError("missing/nonfinite required field")
        except ValueError:
            rejected["missing_or_nonfinite_fields"] += 1
            continue
        key = (row["timestamp_us"], row["sequence"])
        if key in seen:
            rejected["duplicate_row"] += 1
            continue
        seen.add(key)
        all_sequences.append(int(row["sequence"]))
        reasons = []
        for field in ("flow_timing_valid", "gyro_timing_valid", "calibration_valid", "yaw_integration_valid", "diag_rotation_valid"):
            if row[field] != 1:
                reasons.append(field)
        if not .005 <= row["flow_dt_s"] <= .12:
            reasons.append("flow_interval")
        if max(abs(row["attitude_roll_rad"]), abs(row["attitude_pitch_rad"])) > max_tilt:
            reasons.append("tilt_contamination")
        if max(abs(row["delta_roll_rad"]), abs(row["delta_pitch_rad"])) > max_rp_delta:
            reasons.append("roll_pitch_contamination")
        if "translation_x" in row:
            if row.get("yaw_compensation_valid") != 1 or not all(math.isfinite(row.get(k, math.nan)) for k in ("translation_x", "translation_y")):
                reasons.append("yaw_compensation_valid")
        if reasons:
            rejected.update(reasons)
        else:
            rows.append(row)
    settings = sorted({r["rotation_comp_enabled"] for r in rows})
    if len(settings) > 1:
        raise ValueError("mixed compensation settings: analyze each capture separately")
    baseline = [r for r in rows if abs(r["gyro_yaw_rad_s"]) <= still_rate]
    excited = [r for r in rows if abs(r["gyro_yaw_rad_s"]) >= excite_rate]
    fields = ("corrected_x", "corrected_y", "diag_translational_x", "diag_translational_y")
    if rows and all("translation_x" in r and "translation_y" in r and r.get("yaw_compensation_valid")==1 for r in rows):
        fields += ("translation_x", "translation_y")
    fits = {}
    for name, group in (("all_yaw", excited), ("positive_yaw", [r for r in excited if r["delta_yaw_rad"] > 0]),
                        ("negative_yaw", [r for r in excited if r["delta_yaw_rad"] < 0])):
        fits[name] = {field: fit(group, field) for field in fields}
    for lo, hi in ((.2, .5), (.5, 1.), (1., 1.5), (1.5, 2.), (2., float("inf"))):
        group = [r for r in excited if lo <= abs(r["gyro_yaw_rad_s"]) < hi]
        fits[f"abs_rate_{lo}_to_{hi}_rad_s"] = {field: fit(group, field) for field in fields}
    gaps = 0
    for a, b in zip(all_sequences, all_sequences[1:]):
        delta = (b-a) & 0xffffffff
        if delta == 0 or delta >= 0x80000000:
            raise ValueError("sequence reset/order failure: use one capture per file")
        gaps += delta-1
    return {"parsed_rows": parsed, "accepted_rows": len(rows), "rejected_rows": parsed-len(rows),
            "rejection_reasons_nonexclusive": dict(rejected), "sequence_numbers_missing": gaps,
            "accepted_duration_s": sum(r["flow_dt_s"] for r in rows),
            "baseline_rows": len(baseline), "excited_rows": len(excited),
            "rotation_comp_enabled": settings,
            "baseline": {f: moments([r[f] for r in baseline]) for f in fields},
            "fits": fits, "capture_summary": summary_lines,
            "quality_limits": {"max_tilt_rad": max_tilt, "max_roll_pitch_delta_rad": max_rp_delta,
                               "still_yaw_rate_rad_s": still_rate, "excited_yaw_rate_rad_s": excite_rate},
            "limitations": ["Physical XY translation, lever arm and texture dependence cannot be separated from aggregate FLOW alone.",
                            "Repeat at constant frame cadence, multiple rates/heights/textures and measured sensor offsets.",
                            "Positive/negative yaw use signed delta; a consistent linear model has SAME signed slope in both directions.",
                            "No automatic verdict or coefficient application; inspect actual counts, coverage and capture drops."]}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("capture", type=Path)
    parser.add_argument("--output", type=Path)
    parser.add_argument("--max-tilt-deg", type=float, default=10)
    parser.add_argument("--max-rp-delta-rad", type=float, default=.003)
    args = parser.parse_args()
    report = analyze(args.capture.read_text(encoding="utf-8-sig", errors="replace"),
                     math.radians(args.max_tilt_deg), args.max_rp_delta_rad)
    output = json.dumps(report, indent=2, allow_nan=False)
    if args.output:
        args.output.write_text(output+"\n", encoding="utf-8")
    else:
        print(output)


if __name__ == "__main__":
    main()
