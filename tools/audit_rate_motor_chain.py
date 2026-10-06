"""Audit logged QUADX commands; never interpret command telemetry as motor RPM.

Explicit windows avoid automatically treating impact as flight. Fractions are
row-weighted. PID terms precede output clamp, TPA and mixer authority limiting;
therefore compare signs, not equality of their magnitudes.
"""
import argparse
import json
import math
import statistics
from pathlib import Path
from review_oct03_logs import read


def motor_axes(motors, minimum, maximum, yaw_reverse):
    """Invert ordinary QUADX; return axes in raw PID sign convention."""
    scale = (maximum - minimum) / 2
    if scale <= 0:
        raise ValueError('Invalid analog motor range')
    m0, m1, m2, m3 = motors
    return ((-m0-m1+m2+m3)/(4*scale),
            (m0-m1+m2-m3)/(4*scale),
            (-m0+m1+m2-m3)/(4*scale)*(1 if yaw_reverse else -1))


def audit(path, start, end, minimum=1130, maximum=2000, yaw_reverse=False):
    meta, data = read(path)
    if not data or end <= start:
        raise ValueError('Empty file or invalid window')
    origin = data[0]['time']
    required = ['time', 'flightModeFlags'] + [f'motor[{i}]' for i in range(4)]
    required += [f'{field}[{i}]' for field in ('gyroADC', 'setpoint', 'axisP', 'axisI', 'axisF') for i in range(3)]
    required += ['axisD[0]', 'axisD[1]']  # yaw D is omitted by this firmware
    rows = [r for r in data if all(math.isfinite(r[k]) for k in required)
            and start <= (r['time']-origin)/1e6 < end
            and int(r['flightModeFlags']) & 1]
    if len(rows) < 10:
        raise ValueError('Fewer than ten finite armed rows in window')
    applied = [motor_axes([r[f'motor[{i}]'] for i in range(4)], minimum, maximum, yaw_reverse) for r in rows]
    result = {'file': path.name, 'window_s': [start, end], 'rows': len(rows),
              'assumptions': {'mixer': 'QUADX', 'analog_min': minimum,
                              'analog_max': maximum, 'yaw_reverse': yaw_reverse},
              'mode_masks': sorted({int(r['flightModeFlags']) for r in rows}),
              'motor_at_max_row_fraction': sum(max(r[f'motor[{i}]'] for i in range(4)) >= maximum-1 for r in rows)/len(rows),
              'axes': {}}
    for a, name in enumerate(('roll', 'pitch', 'yaw')):
        total = [sum(r.get(f'axis{x}[{a}]', 0) for x in 'PIDF') for r in rows]
        errors = [r[f'setpoint[{a}]']-r[f'gyroADC[{a}]'] for r in rows]
        # Ignore tiny rounded commands and near-zero tracking error.
        usable = [i for i in range(len(rows)) if abs(total[i]) >= 10 and abs(applied[i][a]) >= .01]
        tracking = [i for i in range(len(rows)) if abs(errors[i]) >= 20 and abs(applied[i][a]) >= .01]
        p_active = [i for i,r in enumerate(rows) if abs(r[f'axisP[{a}]']) >= 10]
        fraction = lambda indexes, predicate: sum(predicate(i) for i in indexes)/len(indexes) if indexes else None
        result['axes'][name] = {
            'rate_error_rms_dps': statistics.mean(e*e for e in errors)**.5,
            'pid_motor_sign_compared_rows': len(usable),
            'pid_motor_sign_agreement': fraction(usable, lambda i: total[i]*applied[i][a] > 0),
            'tracking_compared_rows': len(tracking),
            'motor_command_opposes_rate_error_fraction': fraction(tracking, lambda i: applied[i][a]*errors[i] < 0),
            'p_active_rows': len(p_active),
            'pid_sum_opposes_P_fraction': fraction(p_active, lambda i: total[i]*rows[i][f'axisP[{a}]'] < 0),
        }
    return result


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('csv', type=Path)
    parser.add_argument('--start', type=float, required=True)
    parser.add_argument('--end', type=float, required=True)
    parser.add_argument('--motor-min', type=int, default=1130)
    parser.add_argument('--motor-max', type=int, default=2000)
    parser.add_argument('--yaw-reverse', action='store_true')
    args = parser.parse_args()
    print(json.dumps(audit(args.csv, args.start, args.end, args.motor_min,
                           args.motor_max, args.yaw_reverse), indent=2, allow_nan=False))
