"""Rank only gaits passing eight distinct starts. Run beside the two result CSVs."""
from collections import defaultdict
import csv
from statistics import mean


def summarize():
    cases = defaultdict(dict)
    phases = {i / 8 for i in range(8)}
    for filename in ('pwm-grid.csv', 'pwm-refine.csv'):
        with open(filename) as src:
            for row in csv.DictReader(src):
                key = row['model'], float(row['period']), float(row['input'])
                phase = float(row['phase'])
                if phase in cases[key] or phase not in phases:
                    raise ValueError((key, phase))
                cases[key][phase] = row
    grids = []
    for model in ('standard', 'pro'):
        grid = {(p, v) for m, p, v in cases if m == model}
        grids.append(grid)
        ranking = []
        count = 0
        for p, v in grid:
            results = cases[model, p, v]
            count += len(results)
            rows = list(results.values())
            if any(row['status'] != 'PASS' for row in rows):
                continue
            if results.keys() != phases:
                raise ValueError('Incomplete passing case')
            speeds = [float(row['mps']) for row in rows]
            worst = [max(float(row[k]) for row in rows)
                     for k in ('drift_m','tilt_deg','yaw_deg','brake_m')]
            ranking.append((mean(speeds), p, v, min(speeds), max(speeds), *worst))
        print(model, count, 'trials,', len(ranking), 'qualified of', len(grid))
        print('mean_mps period input min_mps max_mps drift_m tilt_deg yaw_deg brake_m')
        for result in sorted(ranking, reverse=True)[:5]:
            print(*result)
    if grids[0] != grids[1]:
        raise ValueError('Unmatched grids')


if __name__ == '__main__':
    summarize()
