"""Fixed-step speed trials on an unobstructed plane, using Bori's actual gait and motor model."""
import argparse
import math
from pathlib import Path
import subprocess
import sys
import tempfile

import numpy as np
import pybullet as pb
import pybullet_data
from ament_index_python.packages import get_package_share_directory, get_package_prefix

sys.path.insert(0, str(Path(__file__).resolve().parents[1]/'pavlov_mini_pybullet/scripts'))
from ds3218 import Actuators
from pavlov_mini_sim import PavlovMiniSim


def trial(path, speed, period, phase, seconds, model='hybrid', balance=True,
          profile=None, pro_joint='knee', sampler=None):
    sampler = sampler or Path(get_package_prefix('gait_control_ros2'))/'lib/gait_control_ros2/bori_sample'
    inputs = '0 0 0\n'*100 + f'{speed} 0 0\n'*(seconds*100) + '0 0 0\n'*200
    args = [sampler, path, str(phase), str(period), *map(str, profile or ())]
    result = subprocess.run(args, input=inputs,
                            capture_output=True, text=True)
    if result.returncode == 2:
        return 'invalid_target'
    result.check_returncode()
    lines = result.stdout.splitlines()
    pb.resetSimulation()
    pb.setTimeStep(1/240)
    pb.setGravity(0,0,-9.8)
    floor = pb.loadURDF('plane.urdf')
    pb.changeDynamics(floor,-1,lateralFriction=1.,spinningFriction=.01,rollingFriction=.01)
    sim = PavlovMiniSim(str(path), [0,0,.17], [0,0,0], floor)
    order = [lines[0].split().index(n) for n in sim.getRevoluteJointNames()]
    targets = np.loadtxt(lines[1:])[:,order]
    for i,a in zip(sim.index_revolute_joints,targets[0]):
        pb.resetJointState(sim.robot,i,a)
    motors = Actuators(sim, model=model, balance=balance, pro_joint=pro_joint)
    steps = 240*seconds
    positions = []
    work = squared_torque = 0.
    min_z, tilt, heading = 1.,0.,0.
    changes = np.zeros(4,int)
    prev = np.zeros(4,bool)
    for tick in range(steps+720):
        motors.step(targets[tick*100//240])
        pb.stepSimulation()
        pos,q = pb.getBasePositionAndOrientation(sim.robot)
        if profile is not None and 240 <= tick < 240+steps:
            for _, rate, _, torque in pb.getJointStates(sim.robot, motors.ids):
                work += max(0., torque*rate)/240
                squared_torque += torque**2
        positions.append(pos)
        min_z = min(min_z,pos[2])
        tilt = max(tilt,math.degrees(math.acos(np.clip(1-2*(q[0]**2+q[1]**2),-1,1))))
        heading = max(heading,abs(math.degrees(pb.getEulerFromQuaternion(q)[2])))
        if 240 <= tick < 240+steps and tick%4 == 0:
            contact = sim.getFeetContact()
            changes += contact != prev
            prev = contact
    track = np.array(positions[239:])
    track -= track[0].copy()
    distance = track[steps,0]
    drift = np.abs(track[:,1]).max()
    brake = np.linalg.norm(track[steps:,:2]-track[steps,:2],axis=1).max()
    rest = np.linalg.norm(track[-241:,:2]-track[-241,:2],axis=1).max()
    passed = (np.isfinite(track).all() and distance > 0 and min_z >= .12 and tilt <= 15
              and heading <= 10 and drift <= .10 and brake <= .12 and rest <= .025
              and min(changes) >= seconds)
    metrics = f'{"PASS" if passed else "FAIL"},{distance/seconds:.4f},{drift:.4f},{tilt:.2f},{heading:.2f},{min_z:.3f},{brake:.4f},{rest:.4f},{min(changes)}'
    if profile is not None:
        cost = work/distance if distance > 0 else float('inf')
        metrics += f',{cost:.4f},{math.sqrt(squared_torque/(steps*len(motors.ids))):.4f}'
    return metrics


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--sampler', type=Path, help='Override the installed bori_sample executable')
    parser.add_argument('--periods',type=float,nargs='+',default=[.56,.46,.40,.34,.28])
    parser.add_argument('--speeds',type=float,nargs='+',default=[.08,.16,.2,.25,.30,.35,.4,.45,.5,.55,.6,.65,.7])
    parser.add_argument('--phases',type=float,nargs='+',default=[0.])
    parser.add_argument('--seconds',type=int,default=6)
    parser.add_argument('--model',choices=['standard','pro','hybrid'],default='hybrid')
    parser.add_argument('--pro-joint',choices=['hip1','hip2','knee'],default='knee',
                        help='Joint family fitted with PRO servos in hybrid mode')
    parser.add_argument('--no-balance',action='store_true')
    parser.add_argument('--performance',action='store_true',
                        help='Use the compiled simulator trot instead of --periods')
    args = parser.parse_args()
    if args.performance:
        args.periods = ['performance']
    pkg = Path(get_package_share_directory('pavlov_mini_description'))
    xml = (pkg/'urdf/pavlov_mini.urdf').read_text()
    pb.connect(pb.DIRECT)
    pb.setAdditionalSearchPath(pybullet_data.getDataPath())
    print('period,input,phase,status,mps,drift_m,tilt_deg,yaw_deg,min_z,brake_m,rest_m,min_transitions')
    with tempfile.TemporaryDirectory() as folder:
        path = Path(folder)/'robot.urdf'
        path.write_text(xml.replace('package://pavlov_mini_description/',str(pkg)+'/'))
        for period in args.periods:
            for speed in args.speeds:
                for phase in args.phases:
                    print(period,speed,phase,trial(path,speed,period,phase,args.seconds,
                          args.model,not args.no_balance,pro_joint=args.pro_joint,sampler=args.sampler),
                          sep=',',flush=True)
    pb.disconnect()


if __name__ == '__main__':
    main()
