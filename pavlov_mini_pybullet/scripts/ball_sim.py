"""Render a face-mounted RGB camera. World coordinates are only for staging."""
import time
import math
import cv2
import numpy as np
import pybullet as pb
from ball_tracker import Tracker, overlay


class BallSim:
    title = "BORI  |  Ball camera    L: off    R: move ball    Space: stop"

    def __init__(self):
        self.body = None
        self.active = False
        self.window = False
        self.projection = pb.computeProjectionMatrixFOV(57, 4/3, .02, 6)

    def place(self, pos, yaw):
        if self.body is None:
            shape = pb.createVisualShape(pb.GEOM_SPHERE, radius=.035, rgbaColor=[1,.86,.015,1])
            collision = pb.createCollisionShape(pb.GEOM_SPHERE, radius=.035)
            self.body = pb.createMultiBody(.04, collision, shape, [0,0,.035])
            pb.changeDynamics(self.body,-1,rollingFriction=.003,spinningFriction=.003)
        angle = math.radians(yaw+65)
        pb.resetBasePositionAndOrientation(self.body,
            [pos[0]+.98*math.cos(angle),pos[1]+.98*math.sin(angle),.035],[0,0,0,1])
        pb.resetBaseVelocity(self.body,[0,0,0],[0,0,0])
        self.reset()

    def reset(self):
        self.tracker = Tracker()
        self.result = ('Checking',0.,0.,None)
        self.next_frame = 0.

    def stop(self):
        self.active = False
        if self.window:
            cv2.destroyWindow(self.title)
            cv2.waitKey(1)
            self.window = False

    def camera(self, pos, quat):
        rotation = np.array(pb.getMatrixFromQuaternion(quat)).reshape(3,3)
        eye = np.array(pos)+rotation@[.145,0,.03]
        view = pb.computeViewMatrix(eye, eye+rotation@[1,0,-.36],rotation[:,2])
        rgb = pb.getCameraImage(160,120,view,self.projection,shadow=0,
                renderer=pb.ER_TINY_RENDERER, flags=pb.ER_NO_SEGMENTATION_MASK)[2]
        return cv2.cvtColor(np.asarray(rgb).reshape(120,160,4), cv2.COLOR_RGBA2BGR)

    def observe(self, pos, quat, now):
        if now >= self.next_frame:
            frame = self.camera(pos,quat)
            self.result = self.tracker.update(frame,now,time.monotonic())
            self.next_frame = now+.085
            cv2.imshow(self.title,overlay(frame,self.result))
            if not self.window:
                cv2.moveWindow(self.title,12,45)
                self.window = True
        key = cv2.waitKey(1)
        if cv2.getWindowProperty(self.title,cv2.WND_PROP_VISIBLE) < 1:
            return 32
        return key
