#!/usr/bin/env python3
"""ROS 2 Xbox evdev controller for Pavlov Mini."""
import select
import time

import rclpy
from evdev import InputDevice, ecodes
from geometry_msgs.msg import Twist
from pavlov_mini_msgs.srv import ConnectServos, SetGait
from rclpy.node import Node

try:
    from settings import *  # noqa: F403
except ImportError:
    from .settings import *  # noqa: F403


class XboxControllerNode(Node):
    def __init__(self):
        super().__init__('xbox_controller_node')
        self.declare_parameter('robot_name', 'pavlov_mini')
        self.declare_parameter('device', '/dev/input/event12')
        self.robot = self.get_parameter('robot_name').value
        self.device_path = self.get_parameter('device').value
        self.device = None
        self.axis_values = {}
        self.pub = self.create_publisher(Twist, f'/{self.robot}/vel_cmd', 10)
        self.connect_client = self.create_client(ConnectServos, f'/{self.robot}/connect_servos')
        self.gait_client = self.create_client(SetGait, f'/{self.robot}/set_gait')
        self.timer = self.create_timer(0.02, self.poll)

    def _connect(self):
        if self.device is not None:
            return
        try:
            self.device = InputDevice(self.device_path)
            self.get_logger().info(f'Connected to {self.device.name} at {self.device_path}')
        except OSError as exc:
            self.get_logger().warning(f'Controller unavailable at {self.device_path}: {exc}')

    def _service(self, client, request):
        if client.service_is_ready():
            client.call_async(request)
        else:
            self.get_logger().warning('Required control service is not ready')

    def poll(self):
        self._connect()
        if self.device is not None and select.select([self.device], [], [], 0)[0]:
            try:
                for event in self.device.read():
                    if event.type == ecodes.EV_ABS:
                        self.axis_values[event.code] = event.value
                    elif event.type == ecodes.EV_KEY and event.value == 1:
                        if event.code == CODE_CONNECT_SERVOS_BUTTON:
                            req = ConnectServos.Request(); req.connect = True; self._service(self.connect_client, req)
                        elif event.code == CODE_DISCONNECT_SERVOS_BUTTON:
                            req = ConnectServos.Request(); req.connect = False; self._service(self.connect_client, req)
                        else:
                            gaits = {CODE_STOP_SERVOS_BUTTON: 'stop', CODE_DIAGONAL_SERVOS_BUTTON: 'diagonal', CODE_DIAGONAL_FAST_SERVOS_BUTTON: 'diagonal_fast', CODE_TROT_SERVOS_BUTTON: 'trot_slow', CODE_INPLACE_SERVOS_BUTTON: 'inplace'}
                            if self.robot in ('bori', 'bori_sim'):
                                gaits = {CODE_STOP_SERVOS_BUTTON: 'stop', CODE_DIAGONAL_FAST_SERVOS_BUTTON: 'walk'}
                            if event.code in gaits:
                                req = SetGait.Request(); req.gait_filename = gaits[event.code]; self._service(self.gait_client, req)
            except OSError as exc:
                self.get_logger().warning(f'Controller disconnected: {exc}')
                self.device = None
                self.axis_values.clear()
        command = Twist()
        command.linear.x = self._axis(CODE_FORWARD_AXIS, FORWARD_AXIS_REST_VALUE, FORWARD_AXIS_MIN_VALUE, FORWARD_AXIS_MAX_VALUE, MIN_FORWARD_VEL, MAX_FORWARD_VEL)
        command.angular.z = self._axis(CODE_TH_AXIS, TH_AXIS_REST_VALUE, TH_AXIS_MIN_VALUE, TH_AXIS_MAX_VALUE, MIN_TH_VEL, MAX_TH_VEL)
        command.linear.y = self._axis(CODE_SIDE_LEFT_AXIS, SIDE_LEFT_AXIS_REST_VALUE, SIDE_LEFT_AXIS_MIN_VALUE, SIDE_LEFT_AXIS_MAX_VALUE, MIN_SIDE_LEFT_VEL, MAX_SIDE_LEFT_VEL) + self._axis(CODE_SIDE_RIGHT_AXIS, SIDE_RIGHT_AXIS_REST_VALUE, SIDE_RIGHT_AXIS_MIN_VALUE, SIDE_RIGHT_AXIS_MAX_VALUE, MIN_SIDE_RIGHT_VEL, MAX_SIDE_RIGHT_VEL)
        self.pub.publish(command)

    def _axis(self, code, rest, low, high, out_low, out_high):
        value = self.axis_values.get(code, rest)
        if self.device is None or high == low or abs(value-rest) < .04*abs(high-low):
            return 0.0
        for endpoint, speed in ((low, out_low), (high, out_high)):
            if (value-rest)*(endpoint-rest) > 0:
                return float(speed * min(1., (value-rest)/(endpoint-rest)))
        return 0.0


def main(args=None):
    rclpy.init(args=args)
    node = XboxControllerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
