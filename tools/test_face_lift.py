"""Suspend the simulated body, then return it to the floor. Test USB over a PTY."""
import os
import sys
import threading
import tty
from test_actions import (Path, tempfile, pb, pybullet_data, get_package_share_directory,
                          PavlovMiniSim, Actuators, targets)
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'bori_bringup/scripts'))
from face_state import Face
from face import FaceNode


def check(path):
    floor = pb.loadURDF('plane.urdf')
    pb.setGravity(0,0,-9.8)
    sim = PavlovMiniSim(str(path),[0,0,.17],[0,0,0],floor)
    motors = Actuators(sim,balance=True)
    rest = targets(motors.joints,'shake',0)
    for i,a in zip(motors.ids,rest):
        pb.resetJointState(sim.robot,i,a)
    face = Face(0)
    face.rest = True
    states = []
    for k in range(720):
        if k in (240,480):
            # Test fixture holds the chassis above the floor for one second.
            z = .35 if k==240 else .16
            pb.resetBasePositionAndOrientation(sim.robot,[0,0,z],[0,0,0,1])
            pb.setGravity(0,0,0 if k==240 else -9.8)
        motors.step(rest,True)
        pb.stepSimulation()
        face.contact(sim.getFeetContact(),k/240)
        states.append(face.select(k/240))
    assert states[230]=='rest' and 'x' not in states[:360]
    assert states[370:480]==['x']*110 and states[-1]=='rest'
    print('PASS: lifted X after', (states.index('x')-240)/240,'seconds, hearts on landing')
    return [states[i] for i in (230,400,719)]


def usb(states):
    from types import SimpleNamespace
    master, slave = os.openpty()
    tty.setraw(slave)
    seen = []
    def device():
        with os.fdopen(master,'r+b',buffering=0) as port:
            for msg in port:
                seen.append(msg)
                if msg==b'FACE?\n':
                    port.write(b'BORI_FACE,1,3C,3C\n')
                if len(seen)==4:
                    return
    t = threading.Thread(target=device,daemon=True)
    t.start()
    link = SimpleNamespace(port=os.ttyname(slave),retry=0,link=None,
                           get_logger=lambda:SimpleNamespace(info=print))
    for i,name in enumerate(['idle']+states):
        FaceNode.transmit(link,name,i)
    t.join(2)
    assert seen==[b'FACE?\n',b'FACE,rest\n',b'FACE,x\n',b'FACE,rest\n'],seen
    link.link.close()
    os.close(slave)
    print('PASS: simulated USB handshake and expressions')


if __name__=='__main__':
    pkg = Path(get_package_share_directory('pavlov_mini_description'))
    pb.connect(pb.DIRECT)
    pb.setAdditionalSearchPath(pybullet_data.getDataPath())
    with tempfile.TemporaryDirectory() as temp:
        path = Path(temp)/'robot.urdf'
        path.write_text((pkg/'urdf/pavlov_mini.urdf').read_text().replace(
            'package://pavlov_mini_description/',str(pkg)+'/'))
        usb(check(path))
    pb.disconnect()
