"""Summarize groups of eight independent starting phases from tune_trot.py."""
from collections import defaultdict
from statistics import mean
import csv
import sys


def report(path):
    groups = defaultdict(dict)
    with open(path) as src:
        for row in csv.DictReader(src):
            case = tuple(list(row.values())[:7])
            phase = float(row['phase'])
            if phase in groups[case]:
                raise ValueError('Duplicate phase')
            groups[case][phase] = row
    print(path, 'input period duty depth clearance delay offset passes mean_mps min_mps '
          'max_tilt max_drift max_brake mean_J_m mean_rms_Nm')
    for key, samples in groups.items():
        if set(samples) != {i/8 for i in range(8)}:
            raise ValueError('Expected all eight phases')
        rows = list(samples.values())
        if any(row['status'] == 'invalid_target' for row in rows):
            print(*key, 'invalid target')
            continue
        def values(name):
            return [float(row[name]) for row in rows]
        passed = sum(row['status'] == 'PASS' and float(row['tilt_deg']) <= 3 for row in rows)
        print(*key, passed, round(mean(values('mps')),5), min(values('mps')),
              max(values('tilt_deg')), max(values('drift_m')), max(values('brake_m')),
              round(mean(values('positive_J_m')),3), round(mean(values('rms_Nm')),4))


if __name__ == '__main__':
    for path in sys.argv[1:]:
        report(path)
