"""Fixed-step standard DS3218 level-ground experiments, no hardware I/O."""
import argparse
import itertools
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path
from tempfile import TemporaryDirectory

import speed_sweep as sweep

BASE = (.50,.23,.62,.15,.014,0.,0.)
HEADER = ('input,period,duty,depth,clearance,delay,offset,phase,status,mps,drift_m,'
          'tilt_deg,yaw_deg,min_z,brake_m,rest_m,min_transitions,positive_J_m,rms_Nm')


def run(item):
    path, params, phase, seconds = item
    speed, period, *profile = params
    pb = sweep.pb
    pb.connect(pb.DIRECT)
    try:
        pb.setAdditionalSearchPath(sweep.pybullet_data.getDataPath())
        metrics = sweep.trial(path, speed, period, phase, seconds, profile=profile)
        return ','.join(map(str,params)) + f',{phase},{metrics}'
    finally:
        pb.disconnect()


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('output')
    parser.add_argument('--params', type=float, nargs=7, action='append')
    parser.add_argument('--seconds', type=int, default=6)
    parser.add_argument('--starts', type=int, default=8)
    args = parser.parse_args()
    cases = args.params or [BASE]
    pkg = Path(sweep.get_package_share_directory('pavlov_mini_description'))
    xml = (pkg/'urdf/pavlov_mini.urdf').read_text()
    with TemporaryDirectory() as tmp, ProcessPoolExecutor(max_workers=4) as pool:
        path = Path(tmp)/'robot.urdf'
        path.write_text(xml.replace('package://pavlov_mini_description/',str(pkg)+'/'))
        tasks = ((path, params, i/args.starts, args.seconds)
                 for params, i in itertools.product(cases,range(args.starts)))
        with open(args.output,'w') as dest:
            print(HEADER,file=dest)
            for row in pool.map(run,tasks):
                print(row,file=dest,flush=True)


if __name__ == '__main__':
    main()
