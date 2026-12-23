#!/usr/bin/env python3
"""Interactive-marker pose control for ROS 2 / RViz 2."""
import rclpy
from geometry_msgs.msg import Point, PoseStamped
from interactive_markers.interactive_marker_server import InteractiveMarkerServer
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.time import Time
from tf2_ros import Buffer, TransformException, TransformListener
from visualization_msgs.msg import InteractiveMarker, InteractiveMarkerControl, Marker


class ManualControl(Node):
    def __init__(self):
        super().__init__('manual_control')
        self.declare_parameter('robot_name', 'pavlov_mini')
        robot = self.get_parameter('robot_name').value
        self.publisher = self.create_publisher(PoseStamped, f'/{robot}/torso_pose_control', 10)
        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, self)
        self.server = InteractiveMarkerServer(self, f'{robot}/visualization/manual_control')
        self.previous_position = None
        self.timer = self.create_timer(0.5, self.initialize_marker)

    def initialize_marker(self):
        if self.previous_position is not None:
            return
        try:
            transform = self.buffer.lookup_transform('ground', 'base_link', Time(), timeout=Duration(seconds=0.1))
        except TransformException:
            self.get_logger().info('Waiting for ground -> base_link transform', throttle_duration_sec=5.0)
            return
        p = transform.transform.translation
        marker = InteractiveMarker()
        marker.header.frame_id = 'ground'
        marker.pose.position = Point(x=p.x, y=p.y, z=p.z)
        marker.pose.orientation = transform.transform.rotation
        marker.scale = 0.2
        marker.name = 'control_torso'
        marker.description = '6-DOF torso control'
        box = Marker()
        box.type = Marker.CUBE
        box.scale.x = box.scale.y = box.scale.z = 0.1
        box.color.r = box.color.g = box.color.b = 0.5
        box.color.a = 0.25
        visible = InteractiveMarkerControl()
        visible.always_visible = True
        visible.markers.append(box)
        marker.controls.append(visible)
        for name, axis in [('move_x', (1, 0, 0)), ('rotate_x', (1, 0, 0)), ('move_y', (0, 1, 0)), ('rotate_y', (0, 1, 0)), ('move_z', (0, 0, 1)), ('rotate_z', (0, 0, 1))]:
            control = InteractiveMarkerControl()
            control.name = name
            control.orientation.w = 1.0
            control.orientation.x, control.orientation.y, control.orientation.z = axis
            control.interaction_mode = InteractiveMarkerControl.MOVE_AXIS if name.startswith('move') else InteractiveMarkerControl.ROTATE_AXIS
            marker.controls.append(control)
        self.server.insert(marker, self.feedback)
        self.server.applyChanges()
        self.previous_position = True

    def feedback(self, feedback):
        msg = PoseStamped()
        msg.header.frame_id = 'ground'
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.pose = feedback.pose
        self.publisher.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = ManualControl()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
