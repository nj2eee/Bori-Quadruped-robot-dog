"""Check the course geometry, simulated paw contacts and checkpoint stability."""
from pathlib import Path
import math
import sys
import tempfile
import subprocess
import numpy as np
from ament_index_python.packages import get_package_prefix
import pybullet as pb
import pybullet_data
from ament_index_python.packages import get_package_share_directory

sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'pavlov_mini_pybullet/scripts'))
from terrain import Course, checkpoint, PITCH, BASE, TOP, CENTER
from pavlov_mini_sim import PavlovMiniSim
from st3215_hs import Actuators
from skills_sim import targets


def traverse(path, course, ground, speed):
    # 100 Hz actual C++ gait, 240 Hz physics, one second to settle.
    seconds = 45 if speed<=.16 else 12
    binary=Path(get_package_prefix('gait_control_ros2'))/'lib/gait_control_ros2/bori_sample'
    inputs='0 0 0\n'*100+f'{speed} 0 0\n'*(100*seconds)
    lines=subprocess.check_output([binary,path,'0','.23'],input=inputs,text=True).splitlines()
    data=np.loadtxt(lines[1:])
    print('input,key,result,travel_m,drift_m,tilt_deg,elapsed_s,final_z',flush=True)
    for number in (1,6,2,7,3,8,4,9,5,10):
        pos,q=checkpoint(number)
        sim=PavlovMiniSim(str(path),pos,[0,0,0],ground)
        sim.supports.update(course.surfaces)
        pb.resetBasePositionAndOrientation(sim.robot,pos,q)
        motors=Actuators(sim)
        commands=data[:,[lines[0].split().index(n) for n in sim.getRevoluteJointNames()]]
        for i,a in zip(motors.ids,commands[0]):
            pb.resetJointState(sim.robot,i,a)
        result='timeout'
        tilt=drift=0.
        goal = 3.9 if number in (5,10) else 1.9
        limit = 30 if speed<=.16 and number not in (5,10) else seconds
        for k in range(240*(limit+1)):
            motors.step(commands[k*100//240])
            pb.stepSimulation()
            p,o=pb.getBasePositionAndOrientation(sim.robot)
            travel = (p[0]-pos[0])*(-1 if number==10 else 1)
            drift = max(drift,abs(p[1]+((number-1)%5)*PITCH))
            tilt=max(tilt,math.degrees(math.acos(np.clip(1-2*(o[0]**2+o[1]**2),-1,1))))
            if tilt>35 or p[2]<BASE+.07:
                result='fall'
                break
            if drift>.40:
                result='off_line'
                break
            if travel>=goal:
                result='crossed'
                break
        print(speed,number%10,result,round(travel,3),round(drift,3),round(tilt,2),
              round(k/240-1,2),round(p[2],3),sep=',',flush=True)
        pb.removeBody(sim.robot)


def test(path):
    pb.connect(pb.DIRECT)
    pb.setAdditionalSearchPath(pybullet_data.getDataPath())
    pb.setGravity(0,0,-9.8)
    ground = pb.loadURDF('plane.urdf')
    pb.changeVisualShape(ground,-1,rgbaColor=[.1,.14,.2,1])
    # Match the GUI load order for the first checkpoint, then exercise
    # the opposite order with fresh robots on the remaining checkpoints.
    first = None if '--speed' in sys.argv else PavlovMiniSim(str(path),[-3,0,.17],[0,0,0],ground)
    course = Course()
    def height(x,lane,y=0):
        y -= lane*PITCH
        hit = pb.rayTest([x,y,1],[x,y,-1])[0]
        assert hit[0] in course.surfaces
        return hit[3][2]-BASE
    for lane in range(4):
        for x in (0,4.1):
            assert abs(height(x,lane))<.0002
        assert abs(height(2.05,lane)-TOP[lane])<.0002
        for i in range(6):
            x = .55+.20*i
            expected = TOP[lane]*((i+.5)/6 if lane<2 else (i+1)/6)
            for point in (x,4.1-x):
                assert abs(height(point,lane)-expected)<.0002
    assert abs(height(1,4,.4)-height(1,4,-.4)-.8*math.tan(math.radians(8)))<.0002
    print('PASS: all ramp slopes, tread heights, landings and bank')
    if '--preview' in sys.argv:
        from PIL import Image
        view=pb.computeViewMatrixFromYawPitchRoll(CENTER,8.8,22,-49,0,2)
        proj=pb.computeProjectionMatrixFOV(50,1.3,.02,30)
        pixels=pb.getCameraImage(1170,900,view,proj,shadow=1,lightDirection=[-2,-3,5],
                                 renderer=pb.ER_TINY_RENDERER)[2]
        Image.fromarray(pixels[:,:,:3].copy()).save(sys.argv[sys.argv.index('--preview')+1])
    if '--speed' in sys.argv:
        traverse(path,course,ground,float(sys.argv[sys.argv.index('--speed')+1]))
        pb.disconnect()
        return
    for number in (1,1,2,3,4,5,6,7,8,9,10):
        pos,q=checkpoint(number)
        sim=first or PavlovMiniSim(str(path),pos,[0,0,0],ground)
        first=None
        sim.supports.update(course.surfaces)
        pb.resetBasePositionAndOrientation(sim.robot,pos,q)
        motors=Actuators(sim)
        rest=targets(motors.joints,'shake',0)
        for i,a in zip(motors.ids,rest):
            pb.resetJointState(sim.robot,i,a)
        contacts=set()
        for k in range(360):
            if k == 7:  # A checkpoint reset between planner updates must still supply a target.
                motors.held = None
            motors.step(rest)
            pb.stepSimulation()
            if k>300:
                contacts.update(i for i,t in enumerate(sim.getFeetContact()) if t)
        p,orientation=pb.getBasePositionAndOrientation(sim.robot)
        print(number, p,contacts,flush=True)
        assert len(contacts)==4 and abs(pos[2]-p[2])<.03
        assert max(map(abs,pb.getEulerFromQuaternion(orientation)[:2]))<.25
        if sim.robot < min(course.surfaces):
            pb.resetBasePositionAndOrientation(sim.robot,[-3,0,.17],[0,0,0,1])
        else:
            pb.removeBody(sim.robot)
    pb.disconnect()


if __name__=='__main__':
    pkg=Path(get_package_share_directory('pavlov_mini_description'))
    with tempfile.TemporaryDirectory() as folder:
        path=Path(folder)/'robot.urdf'
        path.write_text((pkg/'urdf/pavlov_mini.urdf').read_text().replace(
            'package://pavlov_mini_description/',str(pkg)+'/'))
        test(path)
