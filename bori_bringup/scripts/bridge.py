#!/usr/bin/env python3
"""USB bridge for the Bori PWM sketch. Never arms on startup."""
import time
import serial
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Imu, JointState, BatteryState
from std_msgs.msg import Bool
from pavlov_mini_msgs.msg import ContactDetection
from pavlov_mini_msgs.srv import ConnectServos
from protocol import ordered, calibrate, load_calibration, target, decode


class Bridge(Node):
    def __init__(self):
        super().__init__('bori_bridge')
        port = self.declare_parameter('port', '/dev/ttyACM0').value
        path = self.declare_parameter('calibration', '').value
        self.limit = self.declare_parameter('pack_limit_a', 0.).value
        if not 0 <= self.limit <= 32:
            raise ValueError('Invalid pack_limit_a')
        self.limits = load_calibration(path) if path else None
        self.pack = self.create_publisher(BatteryState, 'pack', 1)
        self.imu = self.create_publisher(Imu, 'imu_data', 1)
        self.feet = self.create_publisher(ContactDetection, 'contact_detection', 1)
        self.create_subscription(JointState, 'joints_control', self.command, 1)
        self.create_service(ConnectServos, 'connect_servos', self.enable)
        self.usb = serial.Serial(port, 115200, timeout=.005, write_timeout=.05, exclusive=True)
        self.buffer = bytearray()
        self.seq = 0
        self.armed = False
        self.upright = False
        self.stamps = dict.fromkeys(('IMU', 'CONTACT', 'SET'), float('-inf'))
        if self.limit:
            self.stamps['POWER'] = float('-inf')
        self.usb.reset_input_buffer()
        self.exchange('DISABLE', 'ACK,DISABLE', 2)
        self.exchange('PING', 'PONG,1')
        for i, row in enumerate(self.limits or []):
            self.exchange(calibrate(i, row), f'ACK,CAL,{i}')
        self.create_timer(.01, self.poll)
        self.armed_pub = self.create_publisher(Bool, 'armed', 1)
        self.create_timer(.05, lambda: self.armed_pub.publish(Bool(data=self.armed and self.ready())))
        self.get_logger().info('Disarmed. ' + ('Calibration loaded.' if path else 'Sensors only.'))

    def send(self, line):
        packet = (line+'\n').encode('ascii')
        if self.usb.write(packet) != len(packet):
            raise OSError('Incomplete serial write')

    def exchange(self, line, expected, timeout=.1):
        self.send(line)
        until = time.monotonic() + timeout
        while time.monotonic() < until:
            msg = self.receive()
            if msg == expected:
                return
        raise TimeoutError(expected)

    def receive(self):
        if b'\n' not in self.buffer:
            self.buffer.extend(self.usb.read(min(4096, self.usb.in_waiting or 1)))
        if len(self.buffer) > 8192:
            raise ValueError('Serial backlog')
        if b'\n' not in self.buffer:
            return
        raw, _, self.buffer = self.buffer.partition(b'\n')
        line = raw.decode('ascii').strip()
        if line.startswith('ERR,'):
            raise ValueError(line)
        if line.startswith(('IMU,', 'CONTACT,', 'POWER,')):
            kind, data = decode(line)
            stamp = self.get_clock().now().to_msg()
            if kind == 'POWER':
                msg = BatteryState()
                msg.header.stamp = stamp
                msg.voltage, msg.current = data[0], -data[1]
                msg.temperature = msg.percentage = msg.capacity = float('nan')
                msg.charge = msg.design_capacity = float('nan')
                msg.present = True
                if self.limit:
                    valid = 10.2 < data[0] <= 12.7 and abs(data[1]) < self.limit
                    self.stamps['POWER'] = time.monotonic() if valid else float('-inf')
                self.pack.publish(msg)
                return line
            if kind == 'IMU':
                msg = Imu()
                msg.header.stamp, msg.header.frame_id = stamp, 'base_link'
                q, g, a = msg.orientation, msg.angular_velocity, msg.linear_acceleration
                q.x, q.y, q.z, q.w = data[:4]
                g.x, g.y, g.z = data[4:7]
                a.x, a.y, a.z = data[7:]
                self.upright = 1 - 2*(q.x*q.x+q.y*q.y) > .70
                self.imu.publish(msg)
            else:
                msg = ContactDetection()
                msg.header.stamp, msg.feet_stance = stamp, data
                self.feet.publish(msg)
            self.stamps[kind] = time.monotonic()
        return line

    def ready(self):
        return bool(self.limits and self.upright and time.monotonic()-min(self.stamps.values()) < .15)

    def off(self):
        self.armed = False
        self.stamps['SET'] = float('-inf')
        self.exchange('DISABLE', 'ACK,DISABLE')

    def enable(self, req, res):
        if not req.connect:
            self.off()
            res.result = True
        elif self.ready():
            self.exchange('ENABLE', 'ACK,ENABLE')
            self.armed = True
            res.result = True
        else:
            self.off()
            res.result = False
        return res

    def command(self, msg):
        if not self.limits:
            return
        self.seq = (self.seq + 1) % (2**32)
        try:
            angles = ordered(msg.name, msg.position)
            self.exchange(target(self.seq, angles, self.limits), f'ACK,SET,{self.seq}')
            self.stamps['SET'] = time.monotonic()
        except ValueError as exc:
            self.off()
            self.get_logger().error(str(exc), throttle_duration_sec=2)

    def poll(self):
        for _ in range(64):
            if not self.usb.in_waiting and b'\n' not in self.buffer:
                break
            msg = self.receive()
            if self.armed and (msg == 'READY,1' or (msg or '').startswith('STATUS,0,')):
                self.off()
                break
        if self.armed and not self.ready():
            self.off()
            self.get_logger().error('Lost telemetry, command timeout, pack fault or excessive tilt')


def main():
    rclpy.init()
    bridge = Bridge()
    try:
        rclpy.spin(bridge)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        try:
            bridge.send('DISABLE')
        finally:
            bridge.usb.close()
            bridge.destroy_node()
            rclpy.try_shutdown()


if __name__ == '__main__':
    main()
