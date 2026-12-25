"""Closed-loop traversals with the course, robot, sensor and motor models."""
from test_course import (Path, math, tempfile, np, pb, pybullet_data,
                         get_package_share_directory, Course, checkpoint,
                         PITCH, BASE, PavlovMiniSim, Actuators, targets)
from terrain_gait import TerrainGait
import argparse


def run(path,course,ground,n,options):
    pos,q=checkpoint(n)
    sim=PavlovMiniSim(str(path),pos,[0,0,0],ground)
    sim.supports.update(course.surfaces)
    pb.resetBasePositionAndOrientation(sim.robot,pos,q)
    motors=Actuators(sim)
    gait=TerrainGait(motors,*options.params)
    for i,a in zip(motors.ids,targets(motors.joints,'shake',0)):
        pb.resetJointState(sim.robot,i,a)
    drift=tilt=distance=0.
    goal=3.9 if options.full or n in (5,10) else 1.9
    result='timeout'
    done=None
    peak=np.zeros(2)
    for k in range(240*(options.seconds+1)):
        motors.step(gait.step(options.speed if k>=240 and done is None else 0.))
        pb.stepSimulation()
        if k%4: continue
        p,o=pb.getBasePositionAndOrientation(sim.robot)
        distance=(p[0]-pos[0])*(-1 if n==10 else 1)
        drift=max(drift,abs(p[1]+((n-1)%5)*PITCH))
        tilt=max(tilt,math.degrees(math.acos(min(1,1-2*(o[0]**2+o[1]**2)))))
        if k>=240:
            peak=np.maximum(peak,np.abs(np.degrees(pb.getEulerFromQuaternion(o)[:2])))
        if tilt>35 or p[2]<BASE+.07:
            result='fall'
            break
        if drift>.40:
            result='off_line'
            break
        if distance>=goal and done is None: done=k
        if done is not None and k-done>=240:
            result='crossed'
            break
    print(n,result,round(distance,3),round(drift,3),round(tilt,2),round(k/240-1,2),*np.round(peak,2),flush=True)
    pb.removeBody(sim.robot)
    return result == 'crossed' and max(peak) < 12


if __name__=='__main__':
    parser=argparse.ArgumentParser()
    parser.add_argument('--params',nargs='*',type=float,default=[])
    parser.add_argument('--lanes',nargs='+',type=int,default=[4,2,3,9,7,8,1,6,5,10])
    parser.add_argument('--full',action='store_true')
    parser.add_argument('--speed',type=float,default=.16)
    parser.add_argument('--seconds',type=int,default=55)
    opt=parser.parse_args()
    pkg=Path(get_package_share_directory('pavlov_mini_description'))
    with tempfile.TemporaryDirectory() as folder:
        path=Path(folder)/'robot.urdf'
        path.write_text((pkg/'urdf/pavlov_mini.urdf').read_text().replace('package://pavlov_mini_description/',str(pkg)+'/'))
        pb.connect(pb.DIRECT)
        pb.setAdditionalSearchPath(pybullet_data.getDataPath())
        pb.setGravity(0,0,-9.8)
        ground=pb.loadURDF('plane.urdf')
        course=Course()
        print('lane result travel_m drift_m max_tilt_deg seconds peak_roll_deg peak_pitch_deg')
        results = [run(path,course,ground,n,opt) for n in opt.lanes if not opt.full or n<=5 or n==10]
        pb.disconnect()
        if not results or not all(results):
            raise SystemExit('Crossing or body attitude check failed')
