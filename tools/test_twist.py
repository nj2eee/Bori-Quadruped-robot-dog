"""Paired input tests and physical paw displacement on the ST3215-HS model."""
from test_actions import (np, pb, pybullet_data, Path, tempfile, get_package_share_directory,
                          PavlovMiniSim, Actuators)
from paired_twist import PairedTwist


def inputs():
    t = PairedTwist()
    def send(f,r,now=.01):
        t.sample([f,0,r,0],now)
        return t.target
    assert send(1,-1)==0
    send(0,0)
    assert send(1,0)==send(1,1)==send(.05,-.05)==0
    assert 0 < send(1,-.5)==send(.5,-1)<t.LIMIT
    assert send(-1,1)==-t.LIMIT
    t.advance(.3,.01)
    assert not t.ready and send(1,-1,.31)==0
    for bad in ([],[float('nan'),0,1,0],[1,0,-2,0],[1,.6,-1,0]):
        t.sample([0]*4,.32)
        t.sample(bad,.33)
        assert not t.ready and t.target==0


def run(path):
    pb.setPhysicsEngineParameter(numSubSteps=PairedTwist.SUBSTEPS)
    pb.setGravity(0,0,-9.8)
    floor = pb.loadURDF('plane.urdf')
    pb.changeDynamics(floor,-1,lateralFriction=1.,spinningFriction=.01,rollingFriction=.01)
    sim = PavlovMiniSim(str(path),[0,0,.17],[0,0,0],floor)
    m = Actuators(sim)
    m.straight = False
    twist = PairedTwist()
    for i,a in zip(m.ids,twist.joints(m)):
        pb.resetJointState(sim.robot,i,a)
    feet = [i for i in range(sim.num_joints) if pb.getJointInfo(sim.robot,i)[12].startswith(b'feet_')]
    assert len(feet)==4
    rows, commands = [], []
    for k in range(240*8):
        now = k/240
        if k%8==0 and now<6:
            f,r = [(0,0),(1,-1),(1,-1),(-1,1),(-1,1),(1,-.5)][int(now)]
            twist.sample([f,0,r,0],now)
        twist.advance(now,1/240)
        cmd = twist.joints(m)
        commands.append(cmd)
        m.step(cmd)
        pb.stepSimulation()
        if k<239:
            continue
        pos,q = pb.getBasePositionAndOrientation(sim.robot)
        paws = np.array([pb.getLinkState(sim.robot,i)[0] for i in feet])
        if k==239:
            start = paws
        drift = np.linalg.norm(paws-start,axis=1).max()
        rows.append([*np.degrees(pb.getEulerFromQuaternion(q)),drift,sum(sim.getFeetContact())])
    a = np.array(rows)
    speed = np.max(np.abs(np.diff(commands,axis=0)))*240
    print('yaw min/max/end deg',min(a[:,2]),max(a[:,2]),a[-1,2],
          'peak tilt components',np.max(abs(a[:,:2]),axis=0),'paw drift mm',max(a[:,3])*1000,
          'contacts min/mean',min(a[:,4]),np.mean(a[:,4]),'peak IK rad/s',speed)
    assert min(a[:,2]) < -3 and max(a[:,2])>3 and abs(a[-1,2])<1
    assert np.max(abs(a[:,:2]))<3 and max(a[:,3])<.005 and min(a[:,4])==4
    assert speed<1 and abs(twist.yaw)<1e-6


if __name__=='__main__':
    inputs()
    pkg = Path(get_package_share_directory('pavlov_mini_description'))
    with tempfile.TemporaryDirectory() as folder:
        path = Path(folder)/'robot.urdf'
        path.write_text((pkg/'urdf/pavlov_mini.urdf').read_text().replace('package://pavlov_mini_description/',str(pkg)+'/'))
        pb.connect(pb.DIRECT)
        pb.setAdditionalSearchPath(pybullet_data.getDataPath())
        run(path)
        pb.disconnect()
