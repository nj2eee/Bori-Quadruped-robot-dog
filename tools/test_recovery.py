"""Free-body recovery trials. Only initial conditions set base pose."""
import sys
import tempfile
from pathlib import Path

import pybullet as pb
import pybullet_data
from ament_index_python.packages import get_package_share_directory

sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'pavlov_mini_pybullet/scripts'))
from pavlov_mini_sim import PavlovMiniSim
from st3215_hs import Actuators
from fall_guard import FallGuard, attitude


def trial(path, roll=0, torque=0., enabled=True):
    pb.resetSimulation()
    pb.setGravity(0,0,-9.8)
    floor = pb.loadURDF('plane.urdf')
    pb.changeDynamics(floor,-1,lateralFriction=1.,spinningFriction=.01,rollingFriction=.01)
    sim = PavlovMiniSim(str(path),[0,0,.17 if not roll else .16],[roll,0,0],floor)
    motors = Actuators(sim)
    guard = FallGuard(motors.joints)
    for i,a in zip(motors.ids,guard.stand):
        pb.resetJointState(sim.robot,i,a)
    last = [-100]*4
    phases = []
    peak = 0
    for k in range(240*11):
        if k%2 == 0:
            for i,touch in enumerate(sim.getFeetContact()):
                if touch:
                    last[i] = k
        feet = [k-i <= 12 for i in last]
        # Let a fallen robot settle before enabling the supervisor.
        cmd = guard.update(motors.imu,feet) if enabled and k>=240 else None
        if not phases or phases[-1]!=guard.state:
            phases.append(guard.state)
        motors.step(cmd if cmd is not None else guard.stand,cmd is None and not roll)
        if torque and 240<=k<264:
            pb.applyExternalTorque(sim.robot,-1,[torque,0,0],pb.WORLD_FRAME)
        pb.stepSimulation()
        tilt = attitude(motors.imu)[0]
        if k>=240:
            peak = max(peak,tilt)
        if k>350 and guard.trigger and guard.state=='ready':
            break
    height = pb.getBasePositionAndOrientation(sim.robot)[0][2]
    ok = guard.state=='ready' and tilt<7 and height>.145 and all(feet)
    print(roll,torque,('OK' if ok else 'FAIL') if enabled else 'baseline',round(peak,1),round(tilt,1),round(height,3),
          [round(t,1) for t in guard.trigger or ()],','.join(phases),flush=True)
    return ok,peak,guard.trigger


if __name__=='__main__':
    # A stuck or suspended robot cannot confirm all four feet. Never loop
    # indefinitely, and never silently resume drives when the IMU levels out.
    joints = {leg: range(i*3,i*3+3) for i,leg in enumerate(('fl','fr','bl','br'))}
    stuck = FallGuard(joints)
    stuck.update(((1.,0.,0.,0.),(0.,0.,0.)),[False]*4)
    for _ in range(240*10):
        stuck.update(((0.,0.,0.,1.),(0.,0.,0.)),[False]*4)
    assert stuck.state == 'assist'
    assert stuck.update(((0.,0.,0.,1.),(0.,0.,0.)),[True]*4) == stuck.tuck
    pkg = Path(get_package_share_directory('pavlov_mini_description'))
    pb.connect(pb.DIRECT)
    pb.setAdditionalSearchPath(pybullet_data.getDataPath())
    with tempfile.TemporaryDirectory() as tmp:
        path = Path(tmp)/'robot.urdf'
        path.write_text((pkg/'urdf/pavlov_mini.urdf').read_text().replace(
            'package://pavlov_mini_description/',str(pkg)+'/'))
        failures = []
        for roll in (90,-90,180,160,-160,75,-75,105,-105,125,-125,140,-140,170,-170):
            ok,peak,trigger = trial(path,roll)
            if not ok or not trigger:
                failures.append(('initial roll',roll))
        for torque in (6,-6,7,-7,8,-8):
            baseline = trial(path,torque=torque,enabled=False)
            ok,peak,trigger = trial(path,torque=torque)
            if not ok or not trigger or not trigger[0]<28<=trigger[1]:
                failures.append(('push',torque))
            if abs(torque)==6 and not peak<60<baseline[1]:
                failures.append(('prevention',torque))
        assert not failures, failures
        print('PASS 15 initial orientations and 6 disturbances')
