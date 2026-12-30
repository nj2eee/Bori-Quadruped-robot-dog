"""Bori USB protocol v1. Positions in radians, PWM in microseconds."""
import json
import math
from pathlib import Path

JOINTS = tuple(f'{j}_{leg}' for leg in ('fl','fr','bl','br')
               for j in ('hip1','hip2','knee'))


def ordered(names, angles):
    if len(names) != 12 or len(angles) != 12 or set(names) != set(JOINTS):
        raise ValueError('Expected 12 unique Bori joints')
    lookup = dict(zip(names, angles))
    if not all(math.isfinite(x) for x in angles):
        raise ValueError('Invalid joint position')
    return [lookup[k] for k in JOINTS]


def load_calibration(path):
    data = json.loads(Path(path).read_text())
    if data.get('verified') is not True or set(data['joints']) != set(JOINTS):
        raise ValueError('Supply a measured and verified calibration for every joint')
    limits = []
    for joint in JOINTS:
        row = data['joints'][joint]
        if len(row) != 4 or not all(type(x) in (float,int) and math.isfinite(x) for x in row):
            raise ValueError(joint)
        lo, hi, start, end = row
        if not (-math.pi <= lo < hi <= math.pi and hi-lo <= math.pi and
                500 <= start <= 2500 and 500 <= end <= 2500 and start != end):
            raise ValueError(joint)
        limits.append(row)
    return limits


def calibrate(i, row):
    lo, hi, start, end = row
    return f'CAL,{i},{lo},{hi},{start},{end},{lo},{hi},{lo},{hi}'


def target(seq, angles, limits):
    if len(angles) != 12 or len(limits) != 12 or any(
            not lo <= x <= hi for x, (lo, hi, _, _) in zip(angles, limits)):
        raise ValueError('Command outside calibrated limits')
    return f'SET,{seq},' + ','.join(f'{x:.8f}' for x in angles)


def decode(line):
    kind, *fields = line.split(',')
    if kind == 'POWER' and len(fields) == 2:
        volts, amps = map(float, fields)
        if 0 <= volts <= 36 and abs(amps) <= 81.92:
            return kind, [volts, amps]
    if kind == 'CONTACT' and len(fields) == 4 and set(fields) <= {'0','1'}:
        return kind, [v == '1' for v in fields]
    if kind == 'IMU' and len(fields) == 10:
        values = list(map(float, fields))
        norm = math.sqrt(sum(x*x for x in values[:4]))
        if all(map(math.isfinite, values)) and .9 < norm < 1.1:
            return kind, [v/norm for v in values[:4]] + values[4:]
    raise ValueError('Bad telemetry')
