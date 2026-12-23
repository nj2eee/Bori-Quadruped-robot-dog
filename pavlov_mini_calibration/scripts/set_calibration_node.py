#!/usr/bin/env python3
"""Load the per-leg servo calibration files and send them to the ROS 2 driver."""
import math
import pathlib
import xml.etree.ElementTree as ET

import rclpy
from ament_index_python.packages import get_package_share_directory
from pavlov_mini_msgs.srv import ConnectServos, SetMotorCalibration
from rclpy.node import Node


class SetCalibrationNode(Node):
    def __init__(self):
        super().__init__('set_calibration_node')
        self.declare_parameter('robot_name', 'pavlov_mini')
        self.declare_parameter('urdf_file', '')
        self.declare_parameter('calibration_file_prefix', 'servo_calibration')
        robot = self.get_parameter('robot_name').value
        self.calibration_dir = pathlib.Path(get_package_share_directory('pavlov_mini_calibration')) / 'calibration'
        urdf_path = self.get_parameter('urdf_file').value
        if not urdf_path:
            urdf_path = str(pathlib.Path(get_package_share_directory('pavlov_mini_description')) / 'urdf' / 'pavlov_mini.urdf')
        self.limits = self._read_limits(urdf_path)
        prefix = self.get_parameter('calibration_file_prefix').value
        self.prefix = prefix
        self.calibration_client = self.create_client(SetMotorCalibration, f'/{robot}/set_motor_calibration')
        self.connect_client = self.create_client(ConnectServos, f'/{robot}/connect_servos')

    @staticmethod
    def _read_limits(urdf_path):
        root = ET.parse(urdf_path).getroot()
        limits = {}
        for joint in root.findall('joint'):
            name = joint.get('name', '')
            limit = joint.find('limit')
            if limit is None:
                continue
            for key in ('hip1', 'hip2', 'knee'):
                if key in name and key not in limits:
                    limits[key] = (float(limit.get('lower', '0')), float(limit.get('upper', '0')))
        if len(limits) != 3:
            raise RuntimeError(f'Expected limits for hip1, hip2 and knee in {urdf_path}; found {sorted(limits)}')
        return limits

    @staticmethod
    def _read_calibration(path):
        fields = {}
        for line in path.read_text().splitlines():
            if ':' not in line or line.lstrip().startswith('#'):
                continue
            key, value = line.split(':', 1)
            try:
                fields[key.strip()] = [float(v.strip()) for v in value.split(',')]
            except ValueError:
                continue
        required = ('calAngles', 'servoPositions', 'angleValues')
        missing = [key for key in required if key not in fields or len(fields[key]) < 2]
        if missing:
            raise RuntimeError(f'{path} is missing calibration values: {missing}')
        return fields

    def _call(self, client, request):
        if not client.wait_for_service(timeout_sec=5.0):
            raise RuntimeError('A required Pavlov Mini calibration service is unavailable')
        future = client.call_async(request)
        rclpy.spin_until_future_complete(self, future, timeout_sec=5.0)
        if not future.done() or future.exception() is not None:
            raise RuntimeError(f'Service call to {client.srv_name} failed')
        return future.result()

    def run(self):
        disconnect = ConnectServos.Request()
        disconnect.connect = False
        self._call(self.connect_client, disconnect)
        for leg in ('fl', 'fr', 'bl', 'br'):
            path = self.calibration_dir / f'{self.prefix}_{leg}.cal'
            data = self._read_calibration(path)
            joint_keys = ('hip1', 'hip2', 'knee')
            for joint_index, joint in enumerate(joint_keys):
                req = SetMotorCalibration.Request()
                req.servo_index = ('fl', 'fr', 'bl', 'br').index(leg) * 3 + joint_index
                req.set_calibration_servo = True
                cal_angles = data['calAngles']
                if joint == 'hip1' and leg.endswith('r'):
                    req.min_cal_angle = -math.radians(cal_angles[0])
                    req.max_cal_angle = -math.radians(cal_angles[1])
                else:
                    req.min_cal_angle = math.radians(cal_angles[0])
                    req.max_cal_angle = math.radians(cal_angles[1])
                req.min_pos_servo, req.max_pos_servo = data['servoPositions'][:2]
                req.min_pos_angle, req.max_pos_angle = data['angleValues'][:2]
                req.min_lim_angle, req.max_lim_angle = self.limits[joint]
                response = self._call(self.calibration_client, req)
                if response is not None and not response.result:
                    self.get_logger().warning(f'Driver rejected calibration for {leg}/{joint}: {response.info}')
                else:
                    self.get_logger().info(f'Sent calibration for {leg}/{joint}')
        reconnect = ConnectServos.Request()
        reconnect.connect = True
        self._call(self.connect_client, reconnect)


def main(args=None):
    rclpy.init(args=args)
    node = SetCalibrationNode()
    try:
        node.run()
    except Exception as exc:
        node.get_logger().error(str(exc))
        raise
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
