"""Exercise both paw switches in isolated PyBullet with simulated contact openings."""
import sys
from pathlib import Path

import pybullet as pb
import rclpy
from pavlov_mini_msgs.srv import SetGait

sys.path.insert(0, str(Path(__file__).resolve().parents[1]/'pavlov_mini_pybullet/scripts'))
from pavlov_mini_pybullet_node import PavlovMiniPybullet
from skills_sim import targets


def check(node):
    def advance(ticks):
        for _ in range(ticks):
            node.step()

    def height():
        return pb.getBasePositionAndOrientation(node.sim.robot)[0][2]

    node.requested = node.rest
    for joint, angle in zip(node.motors.ids,node.rest):
        pb.resetJointState(node.sim.robot,joint,angle)
    node.started = True
    advance(360)
    read = node.sim.getFeetContact
    for index in (0,1):
        result = node.trick(SetGait.Request(gait_filename='sit'),SetGait.Response())
        assert result.result, result.info
        node.requested = targets(node.motors.joints,'sit',1.)
        advance(600)
        low = height()
        assert node.action == 'sit' and node.supported(), (node.action,read())

        def opened():
            contacts = read()
            contacts[index] = False
            return contacts

        node.sim.getFeetContact = opened
        advance(84)
        assert node.action == 'sit'
        node.sim.getFeetContact = read
        advance(48)
        assert node.action == 'stand', (node.action,read())
        node.requested = node.rest
        advance(480)
        print('Front',index,'height (m)',round(low,3),round(height(),3))
        assert node.action == '' and height()-low > .03 and node.supported()


if __name__ == '__main__':
    rclpy.init(args=['--ros-args','-p','robot_name:=bori_sim','-p','use_gui:=false',
                      '-p','face_preview:=false'])
    node = PavlovMiniPybullet()
    try:
        check(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()
