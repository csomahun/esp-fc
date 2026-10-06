"""Read-only CSV audit; output metrics, never modify recordings or firmware.

Percentages are recorded-row occupancy, NOT unique-frame acceptance rates.
Motor >1100 is an activity proxy, not proof of free flight. Mode masks are
recorded AUX selections. Current debug mappings are assumed for these exports;
old custom firmware may differ. Integer rounding and startup NaNs are retained.
"""
import argparse
import collections
import csv
import hashlib
import json
import math
from pathlib import Path
import statistics


def read(path):
    meta = {}
    with path.open(newline="") as stream:
        reader = csv.reader(stream)
        for row in reader:
            if row and row[0] == "loopIteration":
                header = row
                break
            if len(row) > 1:
                meta[row[0]] = row[1]
        else:
            return meta, []
        data = []
        for row in reader:
            if len(row) == len(header):
                try:
                    data.append(dict(zip(header, map(float, row))))
                except ValueError:
                    pass
    return meta, data


def review(path):
    meta, data = read(path)
    out = dict(file=path.name, sha256=hashlib.sha256(path.read_bytes()).hexdigest(),
               firmware=meta.get("Firmware date"), level_pid=meta.get("levelPID"),
               mode=int(meta.get("debug_mode", 0)), rows=len(data))
    if not data:
        return out
    out["duration_s"] = (data[-1]["time"] - data[0]["time"]) / 1e6
    powered = [d for d in data if max(d[f"motor[{i}]"] for i in range(4)) > 1100]
    flags = [d for d in powered if math.isfinite(d["flightModeFlags"])]
    angle = [d for d in flags if int(d["flightModeFlags"]) & 2]
    out.update(powered_rows=len(powered), angle_selected_rows=len(angle),
               known_mode_rows=len(flags))
    if not powered:
        return out

    def pct(rows, predicate):
        return round(100 * sum(bool(predicate(d)) for d in rows) / len(rows), 3) if rows else None

    out.update(yaw_peak_deg_s=max(abs(d["gyroADC[2]"]) for d in powered),
               yaw_above_guard_pct=pct(powered, lambda d: abs(d["gyroADC[2]"]) > 28.65),
               motor_max_pct=pct(powered, lambda d: max(d[f"motor[{i}]"] for i in range(4)) >= 1999),
               angle_selected_pct=pct(flags, lambda d: int(d["flightModeFlags"]) & 2))
    mode = out["mode"]
    if mode == 63:
        for name, bit in [("velocity_valid", 2), ("rotation_valid", 3),
                          ("height_valid", 4), ("pitch_active", 5)]:
            out[name + "_pct"] = pct(powered, lambda d: int(d["debug[7]"]) & (1 << bit))
        out["correction_peak_raw"] = max(abs(d["debug[4]"]) for d in powered)
        # Older custom builds may use different correction scaling: raw retained.
    if mode == 70:
        out["reason_row_counts"] = dict(collections.Counter(int(d["debug[4]"]) for d in powered))
        # Deduplicate consecutive sequence runs, not all equal values forever.
        last = None
        frame_end = []
        for d in powered:
            if last is not None and d["debug[6]"] != last["debug[6]"]:
                frame_end.append(last)
            last = d
        if last is not None:
            frame_end.append(last)
        out["reason_last_row_per_sequence_counts"] = dict(collections.Counter(int(d["debug[4]"]) for d in frame_end))
        out["max_abs_interval_mismatch_us"] = max(abs(d["debug[2]"]) for d in powered)
        out["control_allowed_pct"] = pct(powered, lambda d: int(d["debug[7]"]) & 16)
        out["note"] = "reason may stay ACCEPTED when tick invalidates v.valid; inspect bit3 too"
    if mode == 71:
        out["span_scaled_pct"] = pct(powered, lambda d: int(d["debug[7]"]) & 4)
        out["pitch_request_applied_equal_pct"] = pct(powered, lambda d: d["debug[4]"] == d["debug[5]"])
        if angle:
            out["angle_pitch_error_mean_deg"] = statistics.mean(abs(d["debug[0]"] - d["debug[1]"]) / 100 for d in angle)
            out["angle_pitch_peak_deg"] = max(abs(d["debug[1]"]) / 100 for d in angle)
        out["note"] = "desired angle is not an active attitude target in rate mode"
    if mode == 69:
        out.update(gyro_age_peak_ms=max(d["debug[0]"] for d in powered),
                   accel_age_peak_ms=max(d["debug[1]"] for d in powered),
                   failures_first=data[0]["debug[5]"], failures_last=data[-1]["debug[5]"],
                   gyro_fault_rows_all=sum(bool(int(d["debug[7]"]) & 64) for d in data))
    return out


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("directory", type=Path)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    results = [review(p) for p in sorted(args.directory.glob("BTFL_BLACKBOX_LOG_20261003*.csv"))]
    args.output.write_text(json.dumps(results, indent=2), encoding="utf-8")
    print(f"Reviewed {len(results)} files; {len(set(r['sha256'] for r in results))} unique contents")
    print("Modes:", dict(collections.Counter(r["mode"] for r in results)))
