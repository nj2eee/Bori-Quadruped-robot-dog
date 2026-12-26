#!/usr/bin/env python3
"""Local V4L2 capture, paired with nearby BNO085 samples on the Pi."""
import time
from collections import deque
from threading import Thread, Event
import cv2
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Imu
from pavlov_mini_msgs.msg import Terrain
from terrain_view import View, attitude, SceneMotion
from std_msgs.msg import String


class Observer(Node):
    def __init__(self):
        super().__init__('hp_terrain')
        self.view = View.load(self.declare_parameter('camera_calibration','').value)
        self.device = self.declare_parameter('camera','/dev/video0').value
        self.samples = deque(maxlen=32)
        self.create_subscription(Imu,'imu_data',self.sample,10)
        self.output = self.create_publisher(Terrain,'terrain',1)
        self.scene = SceneMotion()
        self.motion = self.create_publisher(String,'scene_motion',1)
        self.last_frame = None
        self.frames = deque(maxlen=1)
        self.finished = Event()
        self.worker = Thread(target=self.capture, daemon=True)
        self.worker.start()
        self.create_timer(.066, self.process)

    def sample(self, msg):
        q = msg.orientation
        if msg.header.frame_id != 'base_link' or msg.orientation_covariance[0]<0:
            return
        try:
            angles = attitude((q.x,q.y,q.z,q.w))
        except ValueError:
            self.samples.clear()
            return
        stamp = msg.header.stamp
        self.samples.append((stamp.sec*10**9+stamp.nanosec,angles))

    def capture(self):
        cam = cv2.VideoCapture(self.device, cv2.CAP_V4L2)
        try:
            cam.set(cv2.CAP_PROP_FRAME_WIDTH,self.view.size[0])
            cam.set(cv2.CAP_PROP_FRAME_HEIGHT,self.view.size[1])
            cam.set(cv2.CAP_PROP_BUFFERSIZE,1)
            while not self.finished.is_set() and cam.isOpened():
                start = time.monotonic()
                ok, image = cam.read()
                if not ok:
                    break
                if time.monotonic()-start < .15:
                    self.frames.append((self.get_clock().now(),image))
            if not self.finished.is_set():
                self.get_logger().error("Camera unavailable or disconnected")
        finally:
            cam.release()

    def process(self):
        now = self.get_clock().now()
        # Capture and processing have independent clocks. Do not repeat a
        # good classification or count a missing timer slot as a new frame.
        if not self.frames and self.last_frame is not None:
            if 0 <= (now-self.last_frame).nanoseconds < 150_000_000:
                return
        msg = Terrain(kind='unknown')
        msg.header.frame_id = 'hp_camera'
        msg.header.stamp = now.to_msg()
        if self.frames and self.samples:
            stamp, frame = self.frames.pop()
            if self.last_frame is None or (stamp-self.last_frame).nanoseconds > 150_000_000:
                self.view.count = 0
            self.last_frame = stamp
            t, angles = min(self.samples,key=lambda s:abs(s[0]-stamp.nanoseconds))
            if 0 <= (now-stamp).nanoseconds < 150_000_000 and abs(t-stamp.nanoseconds)<50_000_000:
                msg.header.stamp = stamp.to_msg()
                msg.kind,msg.grade_deg = self.view.analyze(frame,*angles)
                direction = self.scene.observe(frame)
                if direction:
                    self.motion.publish(String(data=direction))
            else:
                self.view.count = 0
        else:
            self.view.count = 0
        self.output.publish(msg)


def main():
    rclpy.init()
    cv2.setNumThreads(1)
    node = Observer()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt,rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.finished.set()
        node.worker.join(timeout=1)
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
