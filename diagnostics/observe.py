"""Subscription-only adapter. No command publishers, services or device access."""
import argparse
import base64
import json
import math
from pathlib import Path
import signal
import sys
import time

import rclpy
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import JointState, Imu, BatteryState, CompressedImage
from geometry_msgs.msg import PoseStamped, Twist
from std_msgs.msg import Bool, String
from pavlov_mini_msgs.msg import ContactDetection, Terrain

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'bori_bringup/scripts'))
from protocol import ordered


def attitude(msg):
    x, y, z, w = (getattr(msg.orientation, k) for k in 'xyzw')
    norm = math.hypot(x, y, z, w)
    if msg.orientation_covariance[0] < 0 or not .9 < norm < 1.1:
        raise ValueError('Invalid orientation')
    x, y, z, w = (a/norm for a in (x, y, z, w))
    return [round(math.degrees(a), 3) for a in (
        math.atan2(2*(w*x+y*z), 1-2*(x*x+y*y)),
        math.asin(max(-1., min(1., 2*(w*y-z*x)))),
        math.atan2(2*(w*z+x*y), 1-2*(y*y+z*z)))]


def host(previous):
    data = {}
    try:
        mem = {k: int(v.split()[0]) for k, v in
               (line.split(':') for line in Path('/proc/meminfo').read_text().splitlines())}
        data['ram_pct'] = round(100*(1-mem['MemAvailable']/mem['MemTotal']), 1)
    except (OSError, KeyError, ValueError):
        pass
    try:
        data['temp_c'] = round(float(Path('/sys/class/thermal/thermal_zone0/temp').read_text())/1000, 1)
    except (OSError, ValueError):
        pass
    try:
        ticks = list(map(int, Path('/proc/stat').read_text().splitlines()[0].split()[1:9]))
        total, idle = sum(ticks), sum(ticks[3:5])
        if previous and total > previous[0]:
            data['cpu_pct'] = round(100*(1-(idle-previous[1])/(total-previous[0])), 1)
        previous = total, idle
    except (OSError, IndexError, ValueError):
        pass
    return data, previous


class Observer(Node):
    def __init__(self, args):
        super().__init__('flight_observer', namespace=args.namespace,
                         enable_rosout=False, start_parameter_services=False)
        self.values = {}
        self.errors = 0
        self.last_pose = None
        self.previous = {}
        self.next_camera = 0
        self.host_data = {}
        self.host_ticks = None
        self.host_next = 0

        def listen(kind, topic, key, convert, edge=False):
            def accept(msg):
                # Decimate fast pose/joint streams before serialization.
                if not edge and key in ('imu','command_deg','torque_nm','feet') and key in self.values:
                    if time.monotonic()-self.values[key][0] < .04:
                        return
                try:
                    value = convert(msg)
                    json.dumps(value, allow_nan=False)
                except (ValueError, TypeError, IndexError, OverflowError):
                    self.errors += 1
                    self.values.pop(key, None)
                    return
                self.values[key] = (time.monotonic(), value)
                if edge and value != self.previous.get(key):
                    self.previous[key] = value
                    self.send()
            self.create_subscription(kind, topic, accept, qos_profile_sensor_data)

        for topic, key in [('vel_cmd','requested'), ('guarded_vel','allowed')]:
            listen(Twist, topic, key, lambda m: [round(x, 4) for x in
                   (m.linear.x, m.linear.y, m.angular.z)])
        listen(JointState, 'joints_control', 'command_deg',
               lambda m: [round(math.degrees(x), 2) for x in ordered(m.name, m.position)])
        listen(Imu, 'imu_data', 'imu', attitude)
        listen(ContactDetection, 'contact_detection', 'feet',
               lambda m: list(m.feet_stance) if len(m.feet_stance) == 4 else None)
        listen(BatteryState, 'pack', 'pack',
               lambda m: [round(m.voltage, 2), round(m.current, 2)] if m.present else None)
        listen(Terrain, 'terrain', 'terrain', lambda m: m.kind[:60])
        for topic, key in [('motion_guard','guard'), ('action','action'), ('expression','eyes')]:
            listen(String, topic, key, lambda m: m.data[:80], edge=key != 'eyes')
        for topic in ['armed', 'estop']:
            listen(Bool, topic, topic, lambda m: m.data, edge=True)
        if args.namespace == 'bori_sim':
            listen(JointState, 'joints_state', 'torque_nm',
                   lambda m: [round(x, 4) for x in ordered(m.name, m.effort)])
            self.create_subscription(PoseStamped, 'ground_truth', self.pose, qos_profile_sensor_data)
        if args.camera_topic:
            import cv2
            import numpy as np
            sys.path.insert(0, str(ROOT / 'pavlov_mini_pybullet/scripts'))
            from ball_tracker import detect
            def camera(msg):
                now = time.monotonic()
                if now < self.next_camera:
                    return
                self.next_camera = now + .25
                try:
                    if not 0 < len(msg.data) <= 2000000:
                        raise ValueError()
                    frame = cv2.imdecode(np.frombuffer(msg.data, np.uint8), 1)
                    frame = cv2.resize(frame, (320, 240))
                    ball = detect(frame)
                    if ball:
                        x, y, r = map(round, ball)
                        cv2.circle(frame, (x, y), r, (90, 255, 130), 2)
                    ok, buf = cv2.imencode('.jpg', frame, [cv2.IMWRITE_JPEG_QUALITY, 65])
                    if not ok:
                        raise ValueError()
                    self.values['ball'] = now, bool(ball)
                    self.values['camera'] = now, base64.b64encode(buf).decode()
                except (ValueError, cv2.error):
                    self.errors += 1
                    self.values.pop('camera', None)
                    self.values.pop('ball', None)
            self.create_subscription(CompressedImage, args.camera_topic, camera, qos_profile_sensor_data)
        self.create_timer(.1, self.send)

    def pose(self, msg):
        t = time.monotonic()
        p = msg.pose.position
        if not math.isfinite(p.x+p.y):
            self.errors += 1
            return
        if self.last_pose:
            old, x, y = self.last_pose
            dt = t-old
            if dt < .2:
                return
            if dt < .5:
                self.values['speed'] = t, round(math.hypot(p.x-x, p.y-y)/dt, 4)
        self.last_pose = t, p.x, p.y

    def send(self):
        now = time.monotonic()
        if now >= self.host_next:
            self.host_data, self.host_ticks = host(self.host_ticks)
            self.host_next = now+1
        data = dict(self.host_data, namespace=self.get_namespace(), invalid=self.errors,
                    sample_ms=time.time_ns()//1000000, schema=1)
        for key, (stamp, value) in self.values.items():
            age = now-stamp
            if age <= (1. if key in ('pack','camera','ball','estop','armed','eyes') else .5):
                data[key] = value
        print(json.dumps(data, allow_nan=False, separators=(',',':')), flush=True)


if __name__ == '__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('--namespace', choices=['bori_sim','bori'], default='bori_sim')
    parser.add_argument('--camera-topic', help='Optional CompressedImage topic')
    options = parser.parse_args()
    # Finish an active callback before disposing its ROS context.
    stopping = False

    def request_stop(*_):
        global stopping
        stopping = True

    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    signal.signal(signal.SIGINT, request_stop)
    signal.signal(signal.SIGTERM, request_stop)
    node = Observer(options)
    executor = rclpy.executors.SingleThreadedExecutor()
    executor.add_node(node)
    try:
        while not stopping and rclpy.ok():
            executor.spin_once(timeout_sec=.1)
    except (KeyboardInterrupt, BrokenPipeError, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        executor.shutdown()
        node.destroy_node()
        rclpy.try_shutdown()
