"""Test camera command interlocks with mock sensors and an isolated ROS graph."""
import os
import time
os.environ.update(ROS_DOMAIN_ID='97', ROS_AUTOMATIC_DISCOVERY_RANGE='LOCALHOST')
import rclpy
from std_msgs.msg import Bool
from sensor_msgs.msg import Imu
from geometry_msgs.msg import Twist
from pavlov_mini_msgs.srv import SetGait
from ball_camera import Drive


def check(node):
    def spin(t):
        end = time.monotonic()+t
        while time.monotonic()<end:
            rclpy.spin_once(node,timeout_sec=.005)

    def gait(req,res):
        requests.append(req.gait_filename)
        res.result = True
        return res

    def fresh():
        imu = Imu()
        imu.header.frame_id='base_link'
        imu.header.stamp=node.get_clock().now().to_msg()
        imu.orientation.w=1.
        d.orientation(imu)
        d.armed(Bool(data=True))

    requests,cmd = [],[]
    node.create_service(SetGait,'set_gait',gait)
    node.create_subscription(Twist,'vel_cmd',cmd.append,1)
    d = Drive(node)
    assert d.gait.wait_for_service(timeout_sec=3)
    spin(.3)
    assert not d.start()
    fresh()
    assert d.start()
    spin(.05)
    fresh()
    assert d.command(('Approach',.14,.5,None))
    spin(.04)
    assert cmd[-1].linear.x==.04 and cmd[-1].angular.z==.2
    d.armed(Bool(data=False))
    assert not d.command(('Search',0.,.5,None))
    spin(.05)
    assert cmd[-1]==Twist() and requests==['walk','stop']
    fresh()
    assert d.start()
    spin(.25)
    assert not d.command(('Search',0.,.5,None))
    fresh()
    assert d.start()
    assert not d.command(('Camera fault',0.,0.,None))
    print('PASS: disabled, limited, disarm, stale telemetry and camera failure')


if __name__=='__main__':
    rclpy.init()
    node = rclpy.create_node('ball_drive_test',namespace='/bori_test')
    try:
        check(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()
