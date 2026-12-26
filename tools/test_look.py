"""Measure actual pose and foot movement, without fixing the body or paws."""
from test_actions import (np, pb, pybullet_data, Path, tempfile, get_package_share_directory,
                          PavlovMiniSim, Actuators)
from paired_twist import PavlovLook


def trial(path, motion, frames=None):
    pb.resetSimulation()
    pb.setPhysicsEngineParameter(numSubSteps=motion.SUBSTEPS)
    pb.setGravity(0,0,-9.8)
    floor = pb.loadURDF('plane.urdf')
    pb.changeDynamics(floor,-1,lateralFriction=1.,spinningFriction=.01,rollingFriction=.01)
    sim = PavlovMiniSim(str(path),[0,0,.17],[0,0,0],floor)
    m = Actuators(sim)
    m.straight = False
    for i,a in zip(m.ids,motion.joints(m)):
        pb.resetJointState(sim.robot,i,a)
    feet = [i for i in range(sim.num_joints) if pb.getJointInfo(sim.robot,i)[12].startswith(b'feet_')]
    rows, commands = [], []
    for k in range(240*10):
        if k==240:
            motion.play()
        motion.advance(k/240,1/240)
        m.pitch_reference = motion.pitch
        cmd = motion.joints(m)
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
        rows.append([*np.degrees(pb.getEulerFromQuaternion(q)),drift,sum(sim.getFeetContact()),
                     np.degrees(motion.pitch),np.degrees(motion.yaw)])
        if frames and k%20==0:
            frames(sim,rows[-1])
    a = np.array(rows)
    speed = np.max(np.abs(np.diff(commands,axis=0)))*240
    print('min/max yaw, pitch, end, drift mm, contacts min/mean, speed, tracking error',
          np.round([min(a[:,2]),max(a[:,2]),min(a[:,1]),a[-1,2],max(a[:,3])*1000,
                    min(a[:,4]),np.mean(a[:,4]),speed,max(abs(a[:,1]-a[:,5]))],3))
    return a,speed


def run(frames=None):
    pkg = Path(get_package_share_directory('pavlov_mini_description'))
    seq = Path(get_package_share_directory('gait_control_ros2'))/'sequences/no.sequence'
    with tempfile.TemporaryDirectory() as folder:
        path = Path(folder)/'robot.urdf'
        path.write_text((pkg/'urdf/pavlov_mini.urdf').read_text().replace('package://pavlov_mini_description/',str(pkg)+'/'))
        pb.connect(pb.DIRECT)
        pb.setAdditionalSearchPath(pybullet_data.getDataPath())
        try:
            return trial(path,PavlovLook(seq),frames)
        finally:
            pb.disconnect()


if __name__=='__main__':
    a,speed = run()
    # Tracking checks only. Report foot motion separately from these checks.
    assert min(a[:,2]) < -9 and max(a[:,2]) > 9
    assert min(a[:,1]) < -13 and np.max(abs(a[:,0])) < 3
    assert np.max(abs(a[-1,:3])) < 2 and speed < 1.0472
    assert max(abs(a[:,1]-a[:,5])) < 5 and min(a[:,4]) > 0
    planted = max(a[:,3]) < .005 and min(a[:,4]) == 4
    print('Strict planted-foot check:', 'PASS' if planted else 'FAIL — simulation only')
    pkg = Path(get_package_share_directory('gait_control_ros2'))
    motion = PavlovLook(pkg/'sequences/no.sequence')
    motion.play()
    for k in range(360):
        motion.advance(k/240,1/240)
    motion.stop()
    for k in range(720):
        motion.advance(k/240,1/240)
    assert motion.elapsed is None and max(abs(motion.pitch),abs(motion.yaw))<1e-5
    print('PASS sequence tracking, joint speed and cancellation')
