"""Independent real-time ROS check of the ST run preset, simulation only."""
import math
import os
import signal
import subprocess
import sys
import time
from pathlib import Path

import rclpy
from geometry_msgs.msg import PoseStamped, Twist
from pavlov_mini_msgs.srv import SetGait

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT/'pavlov_mini_pybullet/scripts'))
from bori_modes import RUN


def check(node):
    pub = node.create_publisher(Twist, '/bori_sim/vel_cmd', 1)
    service = node.create_client(SetGait, '/bori_sim/set_gait')
    samples = []

    def record(m):
        p, q = m.pose.position, m.pose.orientation
        tilt = math.degrees(2*math.asin(min(1., math.hypot(q.x, q.y))))
        samples.append((time.monotonic(), p.x, p.y, p.z, tilt))

    node.create_subscription(PoseStamped, '/bori_sim/ground_truth', record, 1)
    assert service.wait_for_service(timeout_sec=15)
    future = service.call_async(SetGait.Request(gait_filename='walk'))
    rclpy.spin_until_future_complete(node, future, timeout_sec=4)
    assert future.result().result
    try:
        for duration, speed in [(2,0.), (6,RUN), (2,0.)]:
            msg = Twist()
            msg.linear.x = speed
            start = time.monotonic()
            next_send = start
            while time.monotonic()-start < duration:
                if time.monotonic() >= next_send:
                    pub.publish(msg)
                    next_send += .04
                rclpy.spin_once(node,timeout_sec=.01)
            assert samples and time.monotonic()-samples[-1][0]<.2
            if speed:
                window = [row for row in samples if row[0]>=start]
                rate = (window[-1][1]-window[0][1])/(window[-1][0]-window[0][0])
                drift = max(abs(row[2]-window[0][2]) for row in window)
        tilt = max(x[4] for x in samples)
        rest = max(math.dist(x[1:3],samples[-1][1:3]) for x in samples if x[0]>samples[-1][0]-1)
        print(f'ROS wall clock {rate:.4f} m/s, drift {drift:.4f} m, tilt {tilt:.2f} deg, rest {rest:.4f} m')
        assert rate>0 and min(x[3] for x in samples)>.12 and tilt<=15 and rest<.025
    finally:
        pub.publish(Twist())


if __name__ == '__main__':
    os.environ.update(ROS_DOMAIN_ID='106', ROS_AUTOMATIC_DISCOVERY_RANGE='LOCALHOST')
    rclpy.init()
    node = rclpy.create_node('st_run_check')
    launch = subprocess.Popen([str(ROOT/'tools/bori'),'sim'], start_new_session=True)
    try:
        check(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()
        if launch.poll() is None:
            launch.send_signal(signal.SIGINT)
            launch.wait(timeout=15)
