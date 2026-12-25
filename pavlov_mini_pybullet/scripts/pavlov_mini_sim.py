"""PyBullet helpers for the Pavlov Mini ROS 2 simulator."""
import time

import numpy as np
import pybullet as pb
from scipy.spatial.transform import Rotation as Rotation


class SimpleLog:
    def __init__(self, logger=None):
        self.logger = logger

    def _log(self, level, msg):
        if self.logger is not None:
            getattr(self.logger, level)(msg)
        else:
            print(f'{level.upper()}: {msg}')

    def debug(self, msg): self._log('debug', msg)
    def info(self, msg): self._log('info', msg)
    def warn(self, msg): self._log('warning', msg)
    def error(self, msg): self._log('error', msg)


class PavlovMiniSim:
    def __init__(self, urdf_path, start_pos, start_euler, ground, logger=None, rgba=(0.2, 0.2, 0.2, 1.0)):
        self.urdf_path = urdf_path
        self.ground = ground
        self.supports = {ground}
        self.logger = SimpleLog(logger)
        self.robot = pb.loadURDF(urdf_path, start_pos, pb.getQuaternionFromEuler(np.radians(start_euler)))
        self.num_joints = pb.getNumJoints(self.robot)
        for index in range(-1, self.num_joints):
            pb.changeVisualShape(self.robot, index, rgbaColor=rgba)
            if index >= 0 and pb.getJointInfo(self.robot, index)[12].startswith(b'feet_'):
                pb.changeDynamics(self.robot, index, lateralFriction=1.0)
        self.prev_lin_vel = np.zeros(3)
        self.prev_ang_vel = np.zeros(3)
        self.timer = time.monotonic()
        names = self.getJointNames()
        self.index_revolute_joints = [i for i, name in enumerate(names) if 'hip' in name or 'knee' in name]

    def getJointNames(self):
        return [pb.getJointInfo(self.robot, i)[1].decode() for i in range(self.num_joints)]

    def getRevoluteJointNames(self):
        names = self.getJointNames()
        return [names[i] for i in self.index_revolute_joints]

    def getMotorJointStates(self):
        states = [pb.getJointState(self.robot, i) for i in self.index_revolute_joints]
        return ([s[0] for s in states], [s[1] for s in states], [s[3] for s in states])

    def getRobotState(self):
        position, orientation = pb.getBasePositionAndOrientation(self.robot)
        linear, angular = pb.getBaseVelocity(self.robot)
        now = time.monotonic()
        dt = max(now - self.timer, 1.0e-6)
        acc = (np.asarray(linear) - self.prev_lin_vel) / dt
        ang_acc = (np.asarray(angular) - self.prev_ang_vel) / dt
        self.timer = now
        self.prev_lin_vel = np.asarray(linear)
        self.prev_ang_vel = np.asarray(angular)
        return position, linear, orientation, angular, acc, ang_acc

    def getLidarData(self, max_dist=8.0, res_deg=1.0):
        position, orientation = pb.getBasePositionAndOrientation(self.robot)
        angles = np.arange(0.0, 2.0 * np.pi, np.radians(res_deg))
        rotation = Rotation.from_quat(orientation).as_matrix()
        starts = np.tile(np.array([position[0], position[1], position[2] + 0.3]), (len(angles), 1))
        rays = np.vstack((max_dist * np.cos(angles), max_dist * np.sin(angles), np.zeros_like(angles))).T
        ends = starts + rays @ rotation.T
        hits = pb.rayTestBatch(starts.tolist(), ends.tolist())
        distances = np.asarray([hit[2] * max_dist for hit in hits], dtype=float)
        return angles, distances

    def setJointPosition(self, joint_positions, velocity=8.0, torque=1.7):
        if len(joint_positions) != len(self.index_revolute_joints):
            self.logger.error(f'Expected {len(self.index_revolute_joints)} joint positions, received {len(joint_positions)}')
            return
        for i, index in enumerate(self.index_revolute_joints):
            pb.setJointMotorControl2(self.robot, index, pb.POSITION_CONTROL, float(joint_positions[i]), maxVelocity=float(velocity), force=float(torque))

    def getFeetContact(self):
        contacts = np.zeros(4, dtype=bool)
        foot_order = ('feet_fl', 'feet_fr', 'feet_bl', 'feet_br')
        # Bullet can report the robot on either side of the contact pair.
        # A bodyB-only filter drops contacts on decks loaded after the robot.
        for contact in pb.getContactPoints():
            a, b, link_a, link_b = contact[1:5]
            if a == self.robot and b in self.supports:
                index = link_a
            elif b == self.robot and a in self.supports:
                index = link_b
            else:
                continue
            link = pb.getJointInfo(self.robot, index)[12].decode() if index >= 0 else 'base'
            if link in foot_order:
                contacts[foot_order.index(link)] = True
        return contacts
