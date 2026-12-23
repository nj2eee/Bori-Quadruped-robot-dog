#!/usr/bin/env python3
"""Publish foot-pressure vectors and foot markers in RViz 2."""
import rclpy
from pavlov_mini_msgs.msg import ContactDetection, FeetPressure, RobotState
from geometry_msgs.msg import Point
from rclpy.node import Node
from visualization_msgs.msg import Marker


class PavlovMiniVisualization(Node):
    def __init__(self):
        super().__init__('pavlov_mini_visualization_node')
        self.declare_parameter('robot_name', 'pavlov_mini')
        robot = self.get_parameter('robot_name').value
        self.pressure = None
        self.pressure_control = None
        self.state = None
        self.contacts = [True] * 4
        prefix = f'/{robot}'
        self.pressure_pub = self.create_publisher(Marker, prefix + '/visualization/feet_pressure', 10)
        self.control_pub = self.create_publisher(Marker, prefix + '/visualization/feet_pressure_control', 10)
        self.feet_pub = self.create_publisher(Marker, prefix + '/visualization/feet_pos', 10)
        self.create_subscription(FeetPressure, prefix + '/feet_pressure', self.on_pressure, 10)
        self.create_subscription(FeetPressure, prefix + '/feet_pressure_control', self.on_pressure_control, 10)
        self.create_subscription(RobotState, prefix + '/state_estimation', self.on_state, 10)
        self.create_subscription(ContactDetection, prefix + '/contact_detection', self.on_contacts, 10)
        self.timer = self.create_timer(1.0 / 30.0, self.publish_markers)

    def on_pressure(self, message): self.pressure = message
    def on_pressure_control(self, message): self.pressure_control = message
    def on_state(self, message): self.state = message
    def on_contacts(self, message): self.contacts = list(message.feet_stance)

    def _pressure_markers(self, message, publisher, color, namespace):
        if message is None:
            return
        for i, name in enumerate(message.leg_name):
            if i >= len(message.pressure_vector) or i >= len(message.feet_pos):
                continue
            origin = message.feet_pos[i]
            force = message.pressure_vector[i]
            marker = Marker()
            marker.header.frame_id = 'odom'
            marker.header.stamp = self.get_clock().now().to_msg()
            marker.ns = f'{namespace}_{name}'
            marker.id = 0
            marker.type = Marker.ARROW
            marker.action = Marker.ADD
            marker.points = [origin, Point(x=origin.x + force.x, y=origin.y + force.y, z=origin.z + force.z)]
            marker.scale.x = 0.008
            marker.scale.y = 0.018
            marker.scale.z = 0.025
            marker.color.r, marker.color.g, marker.color.b, marker.color.a = color
            publisher.publish(marker)

    def publish_markers(self):
        self._pressure_markers(self.pressure, self.pressure_pub, (0.0, 1.0, 0.0, 1.0), 'pressure')
        self._pressure_markers(self.pressure_control, self.control_pub, (1.0, 0.0, 0.0, 1.0), 'pressure_control')
        if self.pressure_control is None:
            return
        for i, (name, position) in enumerate(zip(self.pressure_control.leg_name, self.pressure_control.feet_pos)):
            marker = Marker()
            marker.header.frame_id = 'odom'
            marker.header.stamp = self.get_clock().now().to_msg()
            marker.ns = f'feet_{name}'
            marker.id = 0
            marker.type = Marker.SPHERE
            marker.action = Marker.ADD
            marker.pose.position = position
            marker.pose.orientation.w = 1.0
            marker.scale.x = marker.scale.y = marker.scale.z = 0.025
            contact = self.contacts[i] if i < len(self.contacts) else True
            marker.color.r, marker.color.g, marker.color.b, marker.color.a = ((0.0, 1.0, 0.0, 1.0) if contact else (1.0, 0.0, 0.0, 1.0))
            self.feet_pub.publish(marker)


def main(args=None):
    rclpy.init(args=args)
    node = PavlovMiniVisualization()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
