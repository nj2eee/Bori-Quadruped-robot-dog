"""Recheck the ST3215-HS fixed-step speed ranking from archived UTM logs."""
import csv
import statistics
from collections import defaultdict
from pathlib import Path

DATA = Path(__file__).resolve().parents[1] / 'docs/st3215'


def rank(pattern):
    groups = defaultdict(list)
    for path in sorted(DATA.glob(pattern)):
        with path.open() as stream:
            for row in csv.DictReader(stream):
                groups[float(row['period']), float(row['input'])].append(row)
    print(pattern, sum(map(len, groups.values())), 'trials in', len(groups), 'groups')
    results = []
    for key, rows in groups.items():
        if sorted(float(r['phase']) for r in rows) != [i/8 for i in range(8)]:
            continue
        if all(r['status'] == 'PASS' for r in rows):
            speeds = [float(r['mps']) for r in rows]
            results.append((statistics.mean(speeds), key, min(speeds), max(speeds)))
    return sorted(results, reverse=True)


if __name__ == '__main__':
    rank('speed.*.csv')
    rank('fine.*.csv')
    ranked = rank('long.*.csv')
    print('Top three passing groups (mean, (period, input), min, max)')
    print(*ranked[:3], sep='\n')
    presets = rank('presets.csv')
    print(*presets, sep='\n')
    if len(presets) != 3 or presets[0] != ranked[0]:
        raise SystemExit('Check preset results against speed sweep')
