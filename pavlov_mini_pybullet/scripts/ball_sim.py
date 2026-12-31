"""Render a face-mounted RGB camera. World coordinates are only for staging."""
import time
import socket
import subprocess
import sys
import math
import cv2
import numpy as np
import pybullet as pb
import pybullet_data
from ball_tracker import Tracker, overlay


class BallSim:
    title = "BORI  |  Ball camera    L: off    R: move ball    Space: stop"

    def __init__(self):
        self.body = None
        self.staged = False
        self.active = False
        self.window = False
        self.preview = None
        self.gui = pb.getConnectionInfo()['connectionMethod'] != pb.DIRECT
        # Flat demo only. Rasterizing the robot mesh also stalls DIRECT on
        # the Pi. Mirror the visible floor and target into a lightweight client.
        self.renderer = pb.connect(pb.DIRECT)
        pb.setAdditionalSearchPath(pybullet_data.getDataPath(),physicsClientId=self.renderer)
        pb.loadURDF('plane.urdf',physicsClientId=self.renderer)
        visual = pb.createVisualShape(pb.GEOM_SPHERE,radius=.035,
            rgbaColor=[1,.86,.015,1],physicsClientId=self.renderer)
        self.sprite = pb.createMultiBody(0,-1,visual,physicsClientId=self.renderer)
        self.projection = pb.computeProjectionMatrixFOV(57, 4/3, .02, 6)

    def prepare(self):
        if self.body is None:
            shape = pb.createVisualShape(pb.GEOM_SPHERE, radius=.035, rgbaColor=[1,.86,.015,1])
            collision = pb.createCollisionShape(pb.GEOM_SPHERE, radius=.035)
            self.body = pb.createMultiBody(.04, collision, shape, [0,0,-2])
            pb.changeDynamics(self.body,-1,rollingFriction=.003,spinningFriction=.003)
            self.staged = False

    def place(self, pos, yaw):
        self.prepare()
        self.staged = True
        angle = math.radians(yaw+65)
        pb.resetBasePositionAndOrientation(self.body,
            [pos[0]+.98*math.cos(angle),pos[1]+.98*math.sin(angle),.035],[0,0,0,1])
        pb.resetBaseVelocity(self.body,[0,0,0],[0,0,0])
        self.reset()

    def reset(self):
        self.tracker = Tracker()
        self.result = ('Checking',0.,0.,None)
        self.next_frame = 0.

    def close(self):
        self.stop()
        if pb.isConnected(self.renderer):
            pb.disconnect(self.renderer)

    def stop(self):
        self.active = False
        if self.preview is not None:
            self.channel.close()
            self.preview.terminate()
            try:
                self.preview.wait(timeout=.02)
            except subprocess.TimeoutExpired:
                self.preview.kill()
                self.preview.wait()
            self.preview = None
            self.window = False
        if self.window:
            cv2.destroyWindow(self.title)
            cv2.waitKey(1)
            self.window = False

    def camera(self, pos, quat):
        rotation = np.array(pb.getMatrixFromQuaternion(quat)).reshape(3,3)
        eye = np.array(pos)+rotation@[.145,0,.03]
        view = pb.computeViewMatrix(eye, eye+rotation@[1,0,-.36],rotation[:,2])
        pb.resetBasePositionAndOrientation(self.sprite,*pb.getBasePositionAndOrientation(self.body),
                                               physicsClientId=self.renderer)
        rgb = pb.getCameraImage(160,120,view,self.projection,shadow=0,
                renderer=pb.ER_TINY_RENDERER, flags=pb.ER_NO_SEGMENTATION_MASK,
                physicsClientId=self.renderer)[2]
        return cv2.cvtColor(np.asarray(rgb).reshape(120,160,4), cv2.COLOR_RGBA2BGR)

    def observe(self, pos, quat, now):
        if now >= self.next_frame:
            frame = self.camera(pos,quat)
            self.result = self.tracker.update(frame,now,time.monotonic())
            self.next_frame = now+.085
            if getattr(self,'mobile',False):
                self.jpeg = cv2.imencode('.jpg',overlay(frame,self.result))[1].tobytes()
                return -1
            if self.gui:
                return self.show_async(overlay(frame,self.result))
            cv2.imshow(self.title,overlay(frame,self.result))
            if not self.window:
                cv2.moveWindow(self.title,12,45)
                self.window = True
        if getattr(self,"mobile",False):
            return -1
        if self.gui:
            return self.show_async(None)
        key = cv2.waitKey(1)
        if cv2.getWindowProperty(self.title,cv2.WND_PROP_VISIBLE) < 1:
            return 32
        return key

    def show_async(self, image):
        # Window creation on the VM can block for longer than the IMU timeout.
        # Keep all HighGUI calls outside the physics and sensor callback.
        if self.preview is None:
            self.channel, child = socket.socketpair(type=socket.SOCK_DGRAM)
            self.channel.setblocking(False)
            with child:
                self.preview = subprocess.Popen(
                    [sys.executable, __file__, str(child.fileno())], pass_fds=(child.fileno(),))
        if self.preview.poll() is not None:
            return 32
        try:
            if image is not None:
                try:
                    self.channel.send(cv2.imencode('.jpg', image)[1].tobytes())
                except BlockingIOError:
                    pass  # Drop a preview frame but still read stop keys.
            return self.channel.recv(1)[0]
        except BlockingIOError:
            return -1
        except OSError:
            return 32


if __name__ == '__main__':
    with socket.socket(fileno=int(sys.argv[1])) as channel:
        channel.settimeout(.02)
        shown = False
        while True:
            try:
                data = channel.recv(65536)
                cv2.imshow(BallSim.title, cv2.imdecode(np.frombuffer(data,np.uint8),1))
                if not shown:
                    cv2.moveWindow(BallSim.title,12,45)
                    shown = True
            except socket.timeout:
                pass
            if shown:
                key = cv2.waitKey(1)
                if cv2.getWindowProperty(BallSim.title,cv2.WND_PROP_VISIBLE) < 1:
                    break
                if key in (27,32,ord('l'),ord('L'),ord('r'),ord('R')):
                    channel.send(bytes([key]))
