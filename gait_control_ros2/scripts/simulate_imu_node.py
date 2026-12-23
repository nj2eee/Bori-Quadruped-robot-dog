#!/usr/bin/env python3
import math

import rclpy
from geometry_msgs.msg import TwistStamped
from rclpy.node import Node
from sensor_msgs.msg import Imu


class SimulateIMU(Node):
    def __init__(self):
        super().__init__('simulate_imu_node')
        self.declare_parameter('robot_name', 'pavlov_mini')
        robot_name = self.get_parameter('robot_name').value
        self.imu_pub = self.create_publisher(Imu, f'/{robot_name}/imu_data', 1)
        self.create_subscription(
            TwistStamped, f'/{robot_name}/vel_cmd', self.vel_cmd_cb, 1
        )
        self.yaw_vel = 0.0
        self.yaw = 0.0
        self.imu_data = Imu()
        self.timer = self.create_timer(0.02, self.publish_imu)

    def vel_cmd_cb(self, message):
        self.yaw_vel = max(-0.5, min(0.5, message.twist.angular.z))

    def publish_imu(self):
        dt = 0.02
        self.yaw += self.yaw_vel * dt
        self.imu_data.header.stamp = self.get_clock().now().to_msg()
        self.imu_data.angular_velocity.z = self.yaw_vel
        self.imu_data.orientation.x = 0.0
        self.imu_data.orientation.y = 0.0
        self.imu_data.orientation.z = math.sin(self.yaw / 2.0)
        self.imu_data.orientation.w = math.cos(self.yaw / 2.0)
        self.imu_pub.publish(self.imu_data)


def main(args=None):
    rclpy.init(args=args)
    node = SimulateIMU()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
