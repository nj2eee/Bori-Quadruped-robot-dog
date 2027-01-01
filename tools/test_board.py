"""Pitch and roll a support under the stationary, freely moving robot."""
import argparse
from test_terrain_gait import (Path, math, tempfile, np, pb, pybullet_data,
                               get_package_share_directory, PavlovMiniSim,
                               Actuators, targets, TerrainGait)
from terrain import TiltBoard


def trial(path, adaptive, model='hybrid'):
    pb.resetSimulation()
    pb.setGravity(0,0,-9.8)
    ground=pb.loadURDF('plane.urdf')
    board=TiltBoard()
    x,y,z=board.center
    sim=PavlovMiniSim(str(path),[x,y,z+.17],[0,0,0],ground)
    sim.supports.add(board.body)
    m=Actuators(sim,model=model)
    gait=TerrainGait(m)
    rest=targets(m.joints,'shake',0)
    for i,a in zip(m.ids,rest):
        pb.resetJointState(sim.robot,i,a)
    stats=[]
    for tick in range(int(board.duration*240)):
        t=tick/240
        r,p=board.move(t)
        m.step(gait.step(0.) if adaptive else rest)
        pb.stepSimulation()
        pos,q=pb.getBasePositionAndOrientation(sim.robot)
        roll,pitch,_=pb.getEulerFromQuaternion(q)
        stats.append([t,*np.degrees([r,p,roll,pitch]),math.hypot(pos[0]-x,pos[1]-y),
                      sum(sim.getFeetContact())])
    a=np.array(stats)
    print('adaptive',adaptive,'peak roll/pitch',np.max(abs(a[:,3:5]),axis=0),
          'max shift',max(a[:,5]),'final',a[-1],'mean contacts',np.mean(a[:,6]))
    return a


if __name__=='__main__':
    parser=argparse.ArgumentParser()
    parser.add_argument('--model', choices=('standard','pro','hybrid'), default='hybrid')
    model=parser.parse_args().model
    print('model',model,flush=True)
    pkg=Path(get_package_share_directory('pavlov_mini_description'))
    with tempfile.TemporaryDirectory() as folder:
        path=Path(folder)/'robot.urdf'
        path.write_text((pkg/'urdf/pavlov_mini.urdf').read_text().replace('package://pavlov_mini_description/',str(pkg)+'/'))
        pb.connect(pb.DIRECT)
        pb.setAdditionalSearchPath(pybullet_data.getDataPath())
        base=trial(path,False,model)
        test=trial(path,True,model)
        pb.disconnect()
        assert np.max(abs(test[:,3:5])) < 1., 'Leveling error exceeded one degree'
        assert max(test[:,5]) < .02 and np.mean(test[:,6]) > 3.8
        assert test[-1,6] == 4 and max(abs(test[-1,3:5])) < .1
