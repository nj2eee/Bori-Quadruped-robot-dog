#!/usr/bin/env python3
"""Read-only observer of robot activity. Optional independent USB face output."""
import ctypes
from pathlib import Path
import time

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from std_msgs.msg import String
from std_srvs.srv import SetBool
from pavlov_mini_msgs.msg import ContactDetection, Terrain
from face_state import Face, eye_pattern


class Preview:
    title = 'BORI | OLED preview'

    def __init__(self):
        import cv2
        import numpy as np
        self.cv, self.np = cv2, np
        self.draw = ctypes.CDLL(str(Path(__file__).with_name('libbori_eyes.so'))).draw_eye
        self.draw.argtypes = [ctypes.c_void_p, ctypes.c_char_p, ctypes.c_int, ctypes.c_uint32]
        self.draw.restype = None
        self.buf = np.zeros((8,128), np.uint8)
        cv2.namedWindow(self.title, cv2.WINDOW_AUTOSIZE)
        cv2.moveWindow(self.title, 20, 60)

    def show(self, state, now):
        cv, np = self.cv, self.np
        panel = np.full((205,568,3), (40,29,18), np.uint8)
        for i in range(2):
            self.draw(self.buf.ctypes.data, eye_pattern(state).encode(), i, int(now*1000))
            pixels = np.unpackbits(self.buf, axis=0, bitorder='little')*255
            x = 20+i*272
            panel[16:144,x:x+256] = cv.resize(pixels,(256,128),interpolation=cv.INTER_NEAREST)[:,:,None]
        cv.putText(panel,'BORI   /   '+state.upper(),(20,182),cv.FONT_HERSHEY_SIMPLEX,
                   .75,(110,215,255),2,cv.LINE_AA)
        cv.imshow(self.title,panel)
        return cv.waitKey(1) != 27 and cv.getWindowProperty(self.title,cv.WND_PROP_VISIBLE)>0


class FaceNode(Node):
    def __init__(self):
        super().__init__('face')
        self.state = Face(time.monotonic(), self.get_namespace() == '/bori_sim')
        self.preview = Preview() if self.declare_parameter('preview',False).value else None
        self.port = self.declare_parameter('face_port','').value
        self.link = None
        self.retry = 0
        self.previous = None
        if self.get_namespace() == '/bori_sim':
            self.create_subscription(String,'speech_feedback',
                lambda m:self.state.hear(m.data,time.monotonic()),4)
        self.pub = self.create_publisher(String,'expression',1)
        self.create_subscription(ContactDetection,'contact_detection',
            lambda m:self.state.contact(m.feet_stance,time.monotonic()),1)
        self.create_subscription(String,'action',
            lambda m:self.state.activity(m.data,time.monotonic()),1)
        self.create_subscription(String,'scene_motion',
            lambda m:self.state.watch(m.data,time.monotonic()),1)
        self.create_subscription(Terrain,'terrain',
            lambda m:self.state.terrain(m.kind,time.monotonic()),1)
        # In simulation, show the speed authorized by the motion guard.
        velocity_topic = 'guarded_vel' if self.get_namespace() == '/bori_sim' else 'vel_cmd'
        self.create_subscription(Twist,velocity_topic,self.velocity,1)
        self.create_service(SetBool,'face_rest',self.rest)
        self.create_timer(.05,self.update)

    def rest(self,req,res):
        self.state.rest = req.data
        res.success = True
        res.message = 'Display only'
        return res

    def velocity(self,m):
        self.state.velocity(m.linear.x,m.linear.y,m.angular.z,time.monotonic())

    def transmit(self, state, now):
        import serial
        if now < self.retry:
            return
        try:
            if not self.link:
                self.link = serial.Serial(self.port,115200,timeout=.2,write_timeout=.1,exclusive=True)
                self.link.write(b'FACE?\n')
                reply = self.link.readline(64).strip()
                if not reply.startswith(b'BORI_FACE,1,'):
                    raise OSError('No face handshake')
                self.get_logger().info('OLED addresses (0 = absent): '+repr(reply))
                return
            self.link.write(('FACE,'+eye_pattern(state)+'\n').encode())
        except OSError as err:
            if self.link:
                self.link.close()
            self.link = None
            self.retry = now+2
            self.get_logger().warning(str(err),throttle_duration_sec=10)

    def update(self):
        now = time.monotonic()
        state = self.state.select(now)
        if state != self.previous:
            self.get_logger().info('Eyes: '+state)
            self.previous = state
        self.pub.publish(String(data=state))
        if self.preview and not self.preview.show(state,now):
            self.preview.cv.destroyAllWindows()
            self.preview = None
        if self.port:
            self.transmit(state,now)


def main():
    rclpy.init()
    node = FaceNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt,rclpy.executors.ExternalShutdownException):
        pass
    finally:
        if node.link:
            node.link.close()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
