"""Accelerated mechanical stress tests in DIRECT. No ROS graph or hardware."""
from speed_sweep import (pb, pybullet_data, Path, get_package_share_directory,
                         tempfile, subprocess, np, PavlovMiniSim, Actuators)
from skills_sim import targets
from paired_twist import PairedTwist
import math
import argparse
from ament_index_python.packages import get_package_prefix
import json

def run(path, case, sampler, model='hybrid', pro_joint='knee'):
    pb.resetSimulation()
    pb.setGravity(0,0,-9.8)
    pb.setTimeStep(1/240)
    pb.setPhysicsEngineParameter(numSubSteps=PairedTwist.SUBSTEPS if case=='twist' else 0)
    if case=='walk':
        floor=pb.createMultiBody(0, pb.createCollisionShape(pb.GEOM_BOX, halfExtents=[500,30,5]),
                                 basePosition=[0,0,-5])
    else:
        floor=pb.loadURDF('plane.urdf')
    pb.changeDynamics(floor,-1,lateralFriction=1.,spinningFriction=.01,rollingFriction=.01)
    sim = PavlovMiniSim(str(path),[0,0,.17],[0,0,0],floor)
    m = Actuators(sim, model=model, pro_joint=pro_joint)
    n = dict(walk=1800, transition=400, sit=300, twist=400)[case]
    sequence = None
    rest = targets(m.joints,'shake',0)
    if case in ('walk','transition'):
        steps = ['0 0 0']*100 + [('.56' if case=='transition' and i%400>=200 else '.16')+' 0 0'
                                for i in range(n*100)] + ['0 0 0']*200
        proc = subprocess.run([sampler,path,'0','performance'],
                              input='\n'.join(steps),text=True,capture_output=True,check=True)
        lines = proc.stdout.splitlines()
        sequence = np.loadtxt(lines[1:])[:,[lines[0].split().index(j) for j in m.names]]
        rest = sequence[0]
        del proc, lines, steps
    for i,a in zip(m.ids,rest):
        pb.resetJointState(sim.robot,i,a)
    twist = PairedTwist()
    m.straight = case!='twist'
    if case=='twist':
        for i,a in zip(m.ids,twist.joints(m)):
            pb.resetJointState(sim.robot,i,a)
    peak = torque = drift = yaw = speed = energy = sq = 0.
    min_z = 1.
    low = np.full(12,np.inf)
    high = -low
    completed = 0
    saturated = 0
    max_run = consecutive = 0
    by_joint = np.zeros(12, dtype=int)
    joint_sq = np.zeros(12)
    start = end = None
    for k in range(-240,240*(n+2)):
        t = k/240
        active = 0<=t<n
        cmd = rest
        if sequence is not None:
            cmd = sequence[(k+240)*100//240]
        elif case=='sit' and active:
            cmd = targets(m.joints,'sit' if t%3<1.5 else 'stand',min(1.,t%1.5))
        elif case=='twist':
            if k%8==0:
                f = (1 if t%4<2 else -1) if active else 0
                twist.sample([f,0,-f,0],t+1)
            twist.advance(t+1,1/240)
            cmd = twist.joints(m)
        m.step(cmd)
        pb.stepSimulation()
        p,q = pb.getBasePositionAndOrientation(sim.robot)
        if k==-1: start=p
        if k==n*240-1: end=p
        tilt=math.degrees(math.acos(max(-1,min(1,1-2*(q[0]**2+q[1]**2)))))
        peak=max(peak,tilt)
        drift=max(drift,abs(p[1]))
        yaw=max(yaw,abs(math.degrees(pb.getEulerFromQuaternion(q)[2])))
        min_z=min(min_z,p[2])
        if not all(map(math.isfinite,(*p,*q))) or tilt>35 or p[2]<.065:
            raise RuntimeError((case,t,p,tilt))
        if active:
            states=pb.getJointStates(sim.robot,m.ids)
            angles=[s[0] for s in states]
            low=np.minimum(low,angles)
            high=np.maximum(high,angles)
            # Count all joints at the model ceiling, without changing its torque law.
            limits = np.asarray(m.stall_by_joint)
            limited = np.array([abs(s[3]) >= .999*limit
                                for s,limit in zip(states,limits)])
            joint_sq += np.square([s[3] for s in states])
            by_joint += limited
            saturated += int(limited.sum())
            consecutive = consecutive+1 if limited.any() else 0
            max_run = max(max_run, consecutive)
            for _,v,_,tau in states:
                torque=max(torque,abs(tau))
                speed=max(speed,abs(v))
                energy+=max(0,tau*v)/240
                sq+=tau*tau
            if case=='sit' and k%720==359:
                seated=p[2]
            if case=='sit' and k%720==719:
                completed+=int(seated<.125 and p[2]>.145)
            if case=='twist' and k%480==479:
                completed+=int(math.degrees(pb.getEulerFromQuaternion(q)[2])*twist.yaw>3*abs(twist.yaw))
            if k%14400==14399:
                print(case,round(t),p,peak,flush=True)
    print(json.dumps(dict(case=case,seconds=n,travel=end[0]-start[0],drift=drift,
        servo_model=m.model,pro_joint=m.pro_joint,
        brake=math.dist(p[:2],end[:2]),peak_tilt=peak,max_yaw=yaw,min_z=min_z,
        peak_Nm=torque,stall_Nm=max(m.stall_by_joint),
        stall_Nm_by_joint=dict(zip(m.names,m.stall_by_joint)),
        rms_Nm=math.sqrt(sq/(240*n*12)),
        positive_J=energy,peak_rad_s=speed,max_excursion_deg=max(np.degrees(high-low)),
        saturation_pct=100*saturated/(n*240*12),longest_any_ms=max_run*1000/240,
        saturation_pct_by_joint=dict(zip(m.names,(100*by_joint/(n*240)).tolist())),
        rms_Nm_by_joint=dict(zip(m.names,np.sqrt(joint_sq/(n*240)).tolist())),
        worst_joint_pct=100*int(by_joint.max())/(n*240),
        completed=completed,final_z=p[2],final_tilt=tilt)),flush=True)

if __name__=='__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('cases', nargs='+', choices=('walk','transition','sit','twist'))
    parser.add_argument('--sampler', type=Path, help='Override the installed bori_sample executable')
    parser.add_argument('--model', choices=('standard','pro','hybrid'), default='hybrid')
    parser.add_argument('--pro-joint', choices=('hip1','hip2','knee'), default='knee')
    args=parser.parse_args()
    sampler = args.sampler or Path(get_package_prefix('gait_control_ros2'))/'lib/gait_control_ros2/bori_sample'
    pkg=Path(get_package_share_directory('pavlov_mini_description'))
    pb.connect(pb.DIRECT)
    pb.setAdditionalSearchPath(pybullet_data.getDataPath())
    with tempfile.TemporaryDirectory() as folder:
        path=Path(folder)/'robot.urdf'
        path.write_text((pkg/'urdf/pavlov_mini.urdf').read_text().replace(
            'package://pavlov_mini_description/',str(pkg)+'/'))
        try:
            for case in args.cases:
                run(path,case,sampler,args.model,args.pro_joint)
        finally:
            pb.disconnect()
