"""Compare before/after raw and FLOW-filtered replay, with measured movement times."""
import argparse
import csv
import json
import statistics


def compare(rows, rise, fall, start_window, plateau_window, return_window):
    if not start_window[0] < start_window[1] <= rise < plateau_window[0] < plateau_window[1] <= fall < return_window[0] < return_window[1]:
        raise ValueError("Windows must be chronological and outside movements")
    selected = [r for r in rows if start_window[0] <= float(r["timestamp_us"]) / 1e6 <= return_window[1]]
    if not selected or any(r["valid"] != "1" for r in selected):
        raise ValueError("Missing or invalid estimator data in comparison interval")
    result = {"nominal_high_m": 0.50, "delay_definition": "first 0.35 m crossing after externally supplied movement time"}
    for label, key in (("before_raw", "before_h"), ("after_raw", "final_h"), ("after_flow", "flow_filtered_h")):
        samples = [(float(r["timestamp_us"]) / 1e6, float(r[key])) for r in selected]
        def mean(window):
            values = [v for t, v in samples if window[0] <= t <= window[1]]
            if len(values) < 3:
                raise ValueError("At least three samples per plateau required")
            return statistics.mean(values)
        start, high, end = mean(start_window), mean(plateau_window), mean(return_window)
        up = next((t - rise for t, v in samples if rise <= t < fall and v >= .35), None)
        down = next((t - fall for t, v in samples if t >= fall and v <= .35), None)
        result[label] = {"peak_m": max(v for t, v in samples if t >= rise), "plateau_mean_m": high,
                         "plateau_error_m": high - .50, "rise_delay_s": up, "fall_delay_s": down,
                         "return_to_start_error_m": end - start}
    return result


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("replay_csv")
    p.add_argument("--rise-time", type=float, required=True)
    p.add_argument("--fall-time", type=float, required=True)
    for window in ("start-window", "plateau-window", "return-window"):
        p.add_argument("--" + window, type=float, nargs=2, required=True)
    a = p.parse_args()
    with open(a.replay_csv, newline="") as source:
        rows = list(csv.DictReader(source))
    print(json.dumps(compare(rows, a.rise_time, a.fall_time, a.start_window, a.plateau_window, a.return_window), indent=2))

if __name__ == "__main__":
    main()
