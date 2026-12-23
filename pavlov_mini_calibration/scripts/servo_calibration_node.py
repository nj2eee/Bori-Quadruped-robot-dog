#!/usr/bin/env python3
"""Interactive ROS 2 servo calibration helper; requires the live robot driver."""
import pathlib
import time

import rclpy
from ament_index_python.packages import get_package_share_directory
from pavlov_mini_msgs.srv import SetMotorCalibration
from rclpy.node import Node
from sensor_msgs.msg import JointState


class ServoCalibrationNode(Node):
    def __init__(self):
        super().__init__('servo_calibration_node')
        self.declare_parameter('robot_name', 'pavlov_mini')
        self.robot_name = self.get_parameter('robot_name').value
        self.calibration_dir = pathlib.Path(get_package_share_directory('pavlov_mini_calibration')) / 'calibration'
        self.calibration_client = self.create_client(SetMotorCalibration, f'/{self.robot_name}/set_motor_calibration')
        self.joint_pub = self.create_publisher(JointState, f'/{self.robot_name}/joints_control', 10)
        self.joints = JointState()
        self.joints.name = [f'{leg}_{joint}' for leg in ('fl', 'fr', 'bl', 'br') for joint in ('hip1', 'hip2', 'knee')]
        self.joints.position = [1500.0] * 12
        self.joints.velocity = [0.0] * 12
        self.joints.effort = [-1.0] * 12

    def _call_calibration(self, request):
        if not self.calibration_client.wait_for_service(timeout_sec=5.0):
            raise RuntimeError('The Pavlov Mini set_motor_calibration service is unavailable')
        future = self.calibration_client.call_async(request)
        rclpy.spin_until_future_complete(self, future, timeout_sec=5.0)
        if not future.done() or future.exception() is not None:
            raise RuntimeError('Servo-calibration service call failed')
        return future.result()

    def clear_calibration(self):
        for index in range(12):
            request = SetMotorCalibration.Request()
            request.servo_index = index
            request.set_calibration_servo = False
            self._call_calibration(request)
            rclpy.spin_once(self, timeout_sec=0.01)

    def _publish(self):
        self.joints.header.stamp = self.get_clock().now().to_msg()
        self.joint_pub.publish(self.joints)
        rclpy.spin_once(self, timeout_sec=0.01)

    def calibrate(self):
        self.get_logger().warning('This tool moves servos. Keep the robot supported and clear of obstacles.')
        self.clear_calibration()
        for leg_index, leg in enumerate(('fl', 'fr', 'bl', 'br')):
            print(f'Calibrating {leg}; press Enter to continue or type q to stop.')
            if input().strip().lower() == 'q':
                return
            values = {'calAngles': [], 'servoPositions': [], 'angleValues': []}
            for j, joint in enumerate(('hip1', 'hip2', 'knee')):
                for point in (0, 1):
                    idx = leg_index * 3 + j
                    while True:
                        self._publish()
                        print(f'{leg}/{joint} point {point + 1}: position {self.joints.position[idx]:.1f}; '
                              'enter w/s (1), e/d (10), y to record, q to stop')
                        key = input().strip().lower()
                        if key == 'q':
                            return
                        if key == 'y':
                            break
                        delta = {'w': 1, 's': -1, 'e': 10, 'd': -10}.get(key)
                        if delta is not None:
                            self.joints.position[idx] += delta
                    values['servoPositions'].append(self.joints.position[idx])
                    values['angleValues'].append(self.joints.position[idx])
                    values['calAngles'].append((0.0, 45.0)[point])
                self._publish()
            path = self.calibration_dir / f'servo_calibration_{leg}.cal'
            lines = [f'# ROS 2 calibration capture for {leg}']
            for j, joint in enumerate(('hip1', 'hip2', 'knee')):
                pair = slice(j * 2, j * 2 + 2)
                lines.extend([
                    f'# {joint}',
                    'calAngles: ' + ', '.join(f'{v:.2f}' for v in values['calAngles'][pair]),
                    'servoPositions: ' + ', '.join(f'{v:.2f}' for v in values['servoPositions'][pair]),
                    'angleValues: ' + ', '.join(f'{v:.2f}' for v in values['angleValues'][pair]),
                ])
            print(f'Captured values in memory. Install permissions are read-only; save this text to {path} after review.')
            print('\n'.join(lines))
            time.sleep(0.1)


def main(args=None):
    rclpy.init(args=args)
    node = ServoCalibrationNode()
    try:
        node.calibrate()
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
