"""Reproduce the motor comparison in DIRECT mode. Run from a sourced ROS workspace."""
import argparse
import csv
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path
from tempfile import TemporaryDirectory
import speed_sweep as sweep

HEADER = 'model,period,input,phase,status,mps,drift_m,tilt_deg,yaw_deg,min_z,brake_m,rest_m,min_transitions'


def run_case(case):
    path, model, period, speed = case
    pb = sweep.pb
    pb.connect(pb.DIRECT)
    pb.setAdditionalSearchPath(sweep.pybullet_data.getDataPath())
    try:
        rows = []
        for k in (0, 4, 2, 6, 1, 3, 5, 7):
            result = sweep.trial(path, speed, period, k/8, 6, model)
            rows.append(f'{model},{period},{speed},{k/8},{result}')
            # A single failure disqualifies the combination.
            if not result.startswith('PASS,'):
                break
        return rows
    finally:
        pb.disconnect()


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--refine', action='store_true')
    args = parser.parse_args()
    pkg = Path(sweep.get_package_share_directory('pavlov_mini_description'))
    xml = (pkg/'urdf/pavlov_mini.urdf').read_text()
    with (Path(__file__).parent/'ds-results.csv').open() as src:
        grid = {(float(r['period']), float(r['input'])) for r in csv.DictReader(src)}
    grid.update((p, v) for p in (.22,.24,.26,.28,.30,.32,.34,.36,.38,.40)
                for v in (.26,.30,.34,.38,.42,.46,.50))
    filename = 'pwm-grid.csv'
    if args.refine:
        grid = {(p, v) for p in (.18,.19,.20,.21,.22,.23,.24)
                for v in (.44,.46,.48,.50,.52,.54,.56)} - grid
        filename = 'pwm-refine.csv'
    with TemporaryDirectory() as tmp, ProcessPoolExecutor(max_workers=4) as pool:
        path = Path(tmp)/'robot.urdf'
        path.write_text(xml.replace('package://pavlov_mini_description/',str(pkg)+'/'))
        cases = [(path,m,p,v) for p,v in sorted(grid, key=lambda x: (abs(x[1]-.5), x))
                 for m in ('standard','pro')]
        with open(filename,'w') as dest:
            print(HEADER,file=dest)
            for rows in pool.map(run_case,cases):
                print(*rows,sep='\n',file=dest,flush=True)


if __name__ == '__main__':
    main()
