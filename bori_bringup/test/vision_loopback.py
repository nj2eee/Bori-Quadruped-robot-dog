"""Exercise the camera observer and installed C++ controller without a bridge."""
import json
import math
import os
import subprocess
import tempfile
import time
from pathlib import Path
from test_terrain_view import CONFIG, scene
from hp_terrain import Observer
import rclpy
from ament_index_python.packages import get_package_prefix, get_package_share_directory
from geometry_msgs.msg import Twist
from pavlov_mini_msgs.srv import SetGait
from sensor_msgs.msg import Imu, JointState


class Replay(Observer):
    def capture(self):
        pass


def test():
    os.environ.update(ROS_DOMAIN_ID='84',ROS_AUTOMATIC_DISCOVERY_RANGE='LOCALHOST')
    binary = Path(get_package_prefix('gait_control_ros2'))/'lib/gait_control_ros2/bori_controller'
    urdf = Path(get_package_share_directory('pavlov_mini_description'))/'urdf/pavlov_mini.urdf'
    with tempfile.TemporaryDirectory() as folder:
        cfg = Path(folder)/'synthetic.json'
        cfg.write_text(json.dumps(CONFIG))
        rclpy.init(args=['--ros-args','-r','__ns:=/vision_test','-p','camera_calibration:='+str(cfg)])
        n = Replay()
        from pavlov_mini_msgs.msg import ContactDetection
        contacts = n.create_publisher(ContactDetection,'contact_detection',1)
        imu = n.create_publisher(Imu,'imu_data',1)
        vel = n.create_publisher(Twist,'vel_cmd',1)
        cmd = Twist()
        cmd.linear.x = .06
        service = n.create_client(SetGait,'set_gait')
        joints = []
        n.create_subscription(JointState,'joints_control',lambda m:joints.append(list(m.position)),1)
        process = subprocess.Popen([binary,'--ros-args','-p','robot_name:=vision_test',
                                    '-p','vision_balance:=true','-p','urdf_path:='+str(urdf)])
        def feed(seconds, frame=None, roll=0., pitch=0., send=True):
            start = time.monotonic()
            next_tick = start
            while time.monotonic()-start < seconds:
                if time.monotonic() >= next_tick:
                    now = n.get_clock().now()
                    if frame is not None:
                        n.frames.append((now,frame))
                    if send:
                        m = Imu()
                        m.header.frame_id = 'base_link'
                        m.header.stamp = now.to_msg()
                        m.orientation.x = math.sin(roll/2)
                        m.orientation.y = math.sin(pitch/2)
                        m.orientation.w = math.cos((roll+pitch)/2)
                        imu.publish(m)
                        feet = ContactDetection()
                        feet.header.stamp = m.header.stamp
                        feet.feet_stance = [True]*4
                        contacts.publish(feet)
                    vel.publish(cmd)
                    next_tick += .015
                rclpy.spin_once(n, timeout_sec=.005)
        def walk():
            f = service.call_async(SetGait.Request(gait_filename='walk'))
            rclpy.spin_until_future_complete(n,f,timeout_sec=1.)
            return f.result().result
        try:
            assert service.wait_for_service(timeout_sec=6.)
            feed(1.)
            assert joints and not walk()
            rest = joints[-1]
            feed(.45,roll=.1)
            assert joints[-1][2]<rest[2] and joints[-1][5]>rest[5]
            feed(.45,pitch=.1)
            assert joints[-1][2]>rest[2] and joints[-1][8]<rest[8]
            print('PASS pitch and roll correction directions')
            flat = scene()
            for hazard in (scene(steps=4),None,scene(12),flat*0):
                feed(.65,flat)
                assert walk()
                feed(.55,flat)
                assert max(abs(a-b) for a,b in zip(rest,joints[-1]))>.005
                feed(.95,hazard)
                assert not walk()
                assert max(abs(a-b) for a,b in zip(rest,joints[-1]))<.001
            feed(.7,flat,send=False)
            assert not walk()
            print('PASS walk, stair, camera loss, steep grade, blank view and stale IMU interlocks')
        finally:
            process.terminate()
            process.wait(timeout=5)
            n.destroy_node()
            rclpy.shutdown()


if __name__ == '__main__':
    test()
