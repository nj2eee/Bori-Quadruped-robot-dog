"""Isolated ROS joystick-to-physics test. No hardware bridge or joystick required."""
import math
import os
import signal
import subprocess
import sys
import time

import rclpy
from geometry_msgs.msg import PoseStamped
from sensor_msgs.msg import Joy


def main():
    look = '--look' in sys.argv
    os.environ.update(ROS_DOMAIN_ID='93',ROS_AUTOMATIC_DISCOVERY_RANGE='LOCALHOST')
    rclpy.init()
    node = rclpy.create_node('twist_check')
    pub = node.create_publisher(Joy,'/bori_sim/twist_joy',1)
    yaw, height = [], []
    def record(msg):
        height.append(msg.pose.position.z)
        q = msg.pose.orientation
        yaw.append(math.degrees(math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))))
    node.create_subscription(PoseStamped,'/bori_sim/ground_truth',record,1)
    def drive(pair,seconds,button=False,rest=False):
        end = time.monotonic()+seconds
        start = len(yaw)
        next_send = 0.
        while time.monotonic()<end:
            if pair and time.monotonic()>=next_send:
                msg = Joy(axes=[float(pair[0]),0.,float(pair[1]),0.])
                msg.buttons = [int(button),int(rest)]
                msg.header.stamp = node.get_clock().now().to_msg()
                pub.publish(msg)
                next_send = time.monotonic()+.03
            rclpy.spin_once(node,timeout_sec=.01)
        assert len(yaw)>start
        print(pair,round(yaw[-1],3),flush=True)
        return yaw[-1]
    launch = subprocess.Popen(['ros2','launch','bori_bringup','bori.launch.py','mode:=sim',
                               ('pavlov_look:=true' if look else 'twist_test:=true'),'python:='+sys.executable],start_new_session=True)
    try:
        deadline = time.monotonic()+15
        while not yaw and time.monotonic()<deadline:
            rclpy.spin_once(node,timeout_sec=.1)
        assert yaw and launch.poll() is None
        assert abs(drive((0,0),1.6))<1
        assert abs(drive((1,0),.5))<1
        if look:
            assert abs(drive((1,1),.5))<1
            assert 3 < drive((1,-.5),1.3) < 7
            assert drive((1,-1),1.6)>9
            assert drive((-1,1),3.5)<-9
            assert abs(drive(None,2.5))<1.5
            assert abs(drive((1,-1),.6))<1.5
            drive((0,0),.4)
            assert drive((1,-1),2.)>9
            assert abs(drive((1,-1),2.,button=True))<1.5
        else:
            assert drive((1,-1),1.3)>2.5
            assert drive((-1,1),1.7)<-2.5
            assert abs(drive(None,1.6))<1
        assert abs(drive((1,-1),.6))<1
        drive((0,0),.4)
        standing = height[-1]
        assert drive((1,-1),2.)>2.5
        drive((1,-1),.4,rest=True)
        drive((1,-1),3.5)
        print('standing, rest height', standing, height[-1],flush=True)
        assert .04 < standing-height[-1] < .06 and abs(yaw[-1])<2
        drive((1,-1),.4,rest=True)
        drive((1,-1),1.7)
        assert abs(height[-1]-standing)<.005 and abs(yaw[-1])<2
        drive((0,0),.4)
        assert drive((-1,1),1.5)<-2.5
        print('PASS rest, hold, stand and re-arm')
        print('PASS paired twist, reversal, timeout and neutral interlock')
    finally:
        if launch.poll() is None:
            launch.send_signal(signal.SIGINT)
            try:
                launch.wait(timeout=10)
            except subprocess.TimeoutExpired:
                os.killpg(launch.pid,signal.SIGKILL)
                launch.wait()
        node.destroy_node()
        rclpy.shutdown()


if __name__=='__main__':
    main()
