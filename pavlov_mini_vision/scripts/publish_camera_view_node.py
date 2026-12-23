#!/usr/bin/env python3
"""Publish a locally captured camera frame as a ROS 2 sensor_msgs/Image."""
import cv2
import rclpy
from cv_bridge import CvBridge, CvBridgeError
from rclpy.node import Node
from sensor_msgs.msg import Image


class PublishCameraView(Node):
    def __init__(self):
        super().__init__('pavlov_mini_vision_node')
        self.declare_parameter('device', '/dev/video0')
        self.declare_parameter('topic', '/pavlov_mini/camera')
        self.declare_parameter('frame_id', 'camera_link')
        self.declare_parameter('resize_scale', 0.25)
        self.declare_parameter('rotate_counterclockwise', True)
        device = self.get_parameter('device').value
        self.publisher = self.create_publisher(Image, self.get_parameter('topic').value, 1)
        self.bridge = CvBridge()
        self.scale = float(self.get_parameter('resize_scale').value)
        self.rotate = bool(self.get_parameter('rotate_counterclockwise').value)
        self.frame_id = self.get_parameter('frame_id').value
        self.camera = cv2.VideoCapture(device, getattr(cv2, 'CAP_V4L2', 0))
        if not self.camera.isOpened():
            self.get_logger().warning(f'Camera could not be opened: {device}; the node will keep retrying.')
        self.timer = self.create_timer(0.1, self.publish_frame)

    def publish_frame(self):
        ok, frame = self.camera.read()
        if not ok or frame is None:
            self.get_logger().warning('Camera frame unavailable', throttle_duration_sec=5.0)
            return
        if self.scale > 0.0 and self.scale != 1.0:
            frame = cv2.resize(frame, None, fx=self.scale, fy=self.scale)
        if self.rotate:
            frame = cv2.rotate(frame, cv2.ROTATE_90_COUNTERCLOCKWISE)
        try:
            message = self.bridge.cv2_to_imgmsg(frame, encoding='bgr8')
            message.header.stamp = self.get_clock().now().to_msg()
            message.header.frame_id = self.frame_id
            self.publisher.publish(message)
        except CvBridgeError as exc:
            self.get_logger().error(str(exc))

    def destroy_node(self):
        if self.camera is not None:
            self.camera.release()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = PublishCameraView()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
