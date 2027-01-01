"""Physical outcomes in PyBullet, no base teleportation or artificial launch impulses."""
from pathlib import Path
import sys
import tempfile
import numpy as np
import pybullet as pb
import pybullet_data
from ament_index_python.packages import get_package_share_directory

sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'pavlov_mini_pybullet/scripts'))
from pavlov_mini_sim import PavlovMiniSim
from ds3218 import Actuators
from skills_sim import DURATION, targets


def frame(sim, label):
    from PIL import Image, ImageDraw, ImageFont
    pb.changeVisualShape(sim.robot,-1,rgbaColor=[.95,.39,.08,1])
    view=pb.computeViewMatrixFromYawPitchRoll([0,0,.15],.65,33,-13,0,2)
    proj=pb.computeProjectionMatrixFOV(43,1.6,.01,5)
    pixels=pb.getCameraImage(576,360,view,proj,shadow=1,lightDirection=[1,-2,4],
                             renderer=pb.ER_TINY_RENDERER)[2]
    image=Image.fromarray(pixels[:,:,:3].copy())
    pen=ImageDraw.Draw(image)
    pen.rectangle((0,0,576,32),fill='#102038')
    font=ImageFont.truetype('DejaVuSans-Bold.ttf',15)
    pen.text((12,6),'BORI    /    PYBULLET',font=font,fill='#ffb366')
    pen.text((560,6),label,font=font,fill='white',anchor='ra')
    return image.quantize(128)


def run(path, name, balance=True, frames=None, model='hybrid'):
    pb.resetSimulation()
    pb.setGravity(0,0,-9.8)
    floor=pb.loadURDF('plane.urdf')
    pb.changeDynamics(floor,-1,lateralFriction=1.,spinningFriction=.01,rollingFriction=.01)
    sim=PavlovMiniSim(str(path),[0,0,.17],[0,0,0],floor)
    motors=Actuators(sim,balance=balance,model=model)
    rest=targets(motors.joints,'shake',0)
    for i,a in zip(motors.ids,rest):
        pb.resetJointState(sim.robot,i,a)
    feet=[i for i in range(sim.num_joints) if pb.getJointInfo(sim.robot,i)[12].startswith(b'feet_')]
    rows=[]
    for k in range(-240,240*int(DURATION.get(name,2)+1)):
        t=k/240
        active=name in DURATION and 0<=t<DURATION[name]
        cmd=targets(motors.joints,name,t) if active else rest
        motors.step(cmd,not active)
        if name=='push' and 0<=k<24:
            pb.applyExternalTorque(sim.robot,-1,[1.6,.8,0],pb.WORLD_FRAME)
        pb.stepSimulation()
        p,q=pb.getBasePositionAndOrientation(sim.robot)
        r,y,_=np.degrees(pb.getEulerFromQuaternion(q))
        heights=[pb.getLinkState(sim.robot,i)[0][2] for i in feet]
        contacts=pb.getContactPoints(sim.robot,floor)
        rows.append([t,p[2],r,y,*heights,len(contacts),any(c[3]==-1 for c in contacts),p[1]])
        if frames is not None and k>=0 and k%16==0:
            frames.append(frame(sim,dict(lookup='Look up',shake='Handshake',beg='Seated beg',jump='Jump',dance='Dance')[name]))
    a=np.array(rows)
    print(name,balance,'z range',a[:,1].min(),a[:,1].max(),'max angles',abs(a[:,2:4]).max(axis=0),'end',a[-1,:4],'air',sum(a[240:,8]==0),'rms',np.mean(a[240:,2:4]**2)**.5)
    return a


if __name__=='__main__':
    pkg=Path(get_package_share_directory('pavlov_mini_description'))
    xml=(pkg/'urdf/pavlov_mini.urdf').read_text()
    pb.connect(pb.DIRECT)
    pb.setAdditionalSearchPath(pybullet_data.getDataPath())
    with tempfile.TemporaryDirectory() as tmp:
        path=Path(tmp)/'robot.urdf'
        path.write_text(xml.replace('package://pavlov_mini_description/',str(pkg)+'/'))
        frames=[] if '--gif' in sys.argv else None
        for name in (() if '--push-only' in sys.argv else DURATION):
            a=run(path,name,frames=frames)
            assert abs(a[-1,2:4]).max()<5 and a[-1,1]>.145
            if name=='shake':
                assert (a[:,4]>.04).sum()>120 and np.ptp(a[660:840,4])>.018
            elif name=='dance':
                assert np.ptp(a[:,10])>.02 and np.ptp(a[:,1])>.012
                assert abs(a[:,2:4]).max()<10 and (a[a[:,0]>=0,8]>0).all()
                assert not a[:,9].any()
            elif name=='beg':
                assert ((a[:,4]>.09)&(a[:,5]>.09)&(a[:,3]<-14)).sum()>180
            elif name=='lookup':
                hold=a[(a[:,0]>=1.) & (a[:,0]<=2.)]
                assert np.median(hold[:,3]) < -5 and abs(hold[:,2]).max()<5
                assert (hold[:,8]>0).all() and not a[:,9].any()
            elif name=='jump':
                assert max(a[:,1])>.175 and (a[240:,8]==0).sum()>=4
            else:
                raise AssertionError(f'Untested action {name}')
        for model in ('standard','pro','hybrid'):
            print('model', model)
            on,off=[run(path,'push',enabled,model=model) for enabled in (True,False)]
            assert np.linalg.norm(on[240:,2:4])<np.linalg.norm(off[240:,2:4])
        if frames:
            frames[0].save(sys.argv[sys.argv.index('--gif')+1],save_all=True,
                           append_images=frames[1:],loop=0,duration=70,optimize=False)
        print('PASS: disturbance rejection' if '--push-only' in sys.argv else 'PASS: motion, landing and disturbance rejection')
