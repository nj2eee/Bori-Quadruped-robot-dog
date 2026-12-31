"""Drive the Bori simulator. Render ROS state separately from the physics loop."""
import math
import os
from pathlib import Path
import signal
import subprocess
import sys
import tempfile
import time

import pygame as pg
import pybullet as pb
import pybullet_data
import rclpy
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import PoseStamped, Twist
from pavlov_mini_msgs.srv import SetGait
from sensor_msgs.msg import JointState
from std_msgs.msg import String


sys.path.insert(0, str(Path(__file__).resolve().parents[1]/'pavlov_mini_pybullet/scripts'))
from bori_modes import velocity


def control(keys):
    def axis(plus, minus):
        return int(bool(keys.intersection(plus))) - int(bool(keys.intersection(minus)))
    if pg.K_SPACE in keys:
        return 'Stop', Twist()
    return velocity(axis([pg.K_w, pg.K_UP], [pg.K_s, pg.K_DOWN]),
                    axis([pg.K_a], [pg.K_d]),
                    axis([pg.K_q, pg.K_LEFT], [pg.K_e, pg.K_RIGHT]),
                    bool(keys.intersection((pg.K_LCTRL, pg.K_RCTRL))),
                    bool(keys.intersection((pg.K_LSHIFT, pg.K_RSHIFT))))


class Viewer:
    def __init__(self):
        pg.display.init()
        pg.font.init()
        pg.display.set_caption('Bori | ROS 2 keyboard drive')
        self.screen = pg.display.set_mode((800, 594))
        self.font = pg.font.SysFont('dejavusans', 16)
        self.bold = pg.font.SysFont('dejavusans', 19, bold=True)
        pb.connect(pb.DIRECT)
        pb.setAdditionalSearchPath(pybullet_data.getDataPath())
        pb.loadURDF('plane.urdf')
        pkg = Path(get_package_share_directory('pavlov_mini_description'))
        xml = (pkg/'urdf/pavlov_mini.urdf').read_text()
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp)/'model.urdf'
            path.write_text(xml.replace('package://pavlov_mini_description/', str(pkg)+'/'))
            self.robot = pb.loadURDF(str(path))
        self.indices = {}
        for i in range(-1, pb.getNumJoints(self.robot)):
            if i >= 0:
                self.indices[pb.getJointInfo(self.robot, i)[1].decode()] = i
            color = [.95,.39,.08,1] if i < 0 else [.2,.26,.35,1]
            pb.changeVisualShape(self.robot, i, rgbaColor=color)
        self.proj = pb.computeProjectionMatrixFOV(44, 1.6, .01, 10)

    def draw(self, pose, joints, state, speed, footer=None):
        self.screen.fill('#101e32')
        if pose and joints:
            p, q = pose.position, pose.orientation
            quat = (q.x,q.y,q.z,q.w)
            pb.resetBasePositionAndOrientation(self.robot, (p.x,p.y,p.z), quat)
            for name, angle in zip(joints.name,joints.position):
                pb.resetJointState(self.robot, self.indices[name], angle)
            yaw = math.degrees(pb.getEulerFromQuaternion(quat)[2])
            view = pb.computeViewMatrixFromYawPitchRoll([p.x,p.y,.1],.57,32+yaw,-19,0,2)
            pixels = pb.getCameraImage(640,400,view,self.proj,shadow=1,
                                       lightDirection=[1,-2,4],renderer=pb.ER_TINY_RENDERER)[2]
            frame = pg.image.frombuffer(pixels.tobytes(),(640,400),'RGBA')
            self.screen.blit(pg.transform.scale(frame,(800,500)),(0,48))
        def label(x,y,text,font=None,color='#f3f6fa'):
            self.screen.blit((font or self.font).render(text,True,color),(x,y))
        label(18,12,'BORI   /   SIM',self.bold,'#ffad62')
        label(255,12,state,self.bold,'#76ebce')
        label(645,14,f'{speed:5.1f} cm/s')
        label(15,560,footer or 'WASD  Q/E Turn  Ctrl Slow  Shift Run  T Sit/Stand  H Shake  B Beg  J Jump  M Dance  Space Stop')
        pg.display.flip()


def drive(node, launch):
    view = Viewer()
    vel = node.create_publisher(Twist,'/bori_sim/vel_cmd',1)
    gait = node.create_client(SetGait,'/bori_sim/set_gait')
    data = {}
    def store(key, value):
        data[key] = (time.monotonic(), value)
    node.create_subscription(PoseStamped,'/bori_sim/ground_truth',lambda m: store('pose',m.pose),1)
    node.create_subscription(JointState,'/bori_sim/joints_state',lambda m: store('joints',m),1)
    trick = node.create_client(SetGait,'/bori_sim/trick')
    actions = {pg.K_h:'shake',pg.K_b:'beg',pg.K_j:'jump',pg.K_m:'dance'}
    status = ['idle']
    node.create_subscription(String,'/bori_sim/action',lambda m: status.__setitem__(0,m.data),1)
    keys = set()
    clock = pg.time.Clock()
    last = None
    speed = 0.
    ready = False
    future = None
    try:
        while rclpy.ok() and launch.poll() is None:
            for event in pg.event.get():
                if event.type == pg.QUIT or (event.type == pg.KEYDOWN and event.key == pg.K_ESCAPE):
                    return
                if event.type == pg.WINDOWFOCUSLOST:
                    keys.clear()
                elif event.type == pg.KEYDOWN:
                    if event.key == pg.K_t and trick.service_is_ready():
                        name = 'stand' if status[0]=='sit' else 'sit'
                        trick.call_async(SetGait.Request(gait_filename=name))
                    elif event.key in actions and trick.service_is_ready():
                        trick.call_async(SetGait.Request(gait_filename=actions[event.key]))
                    if event.key == pg.K_SPACE:
                        keys.clear()
                    keys.add(event.key)
                elif event.type == pg.KEYUP:
                    keys.discard(event.key)
            for _ in range(5):
                rclpy.spin_once(node,timeout_sec=0.)
            if not future and gait.service_is_ready():
                future = gait.call_async(SetGait.Request(gait_filename='walk'))
            if future and future.done():
                ready = future.result().result
            now = time.monotonic()
            fresh = len(data)==2 and all(now-t < .3 for t,_ in data.values())
            if status[0] not in ('idle','sit') or not ready or not fresh or not pg.key.get_focused():
                keys.clear()
            mode, msg = control(keys)
            vel.publish(msg)
            moving = msg.linear.x or msg.linear.y or msg.angular.z
            state = mode if moving else 'Ready   /   Hold W to walk'
            if not pg.key.get_focused():
                state = 'Click here to drive'
            if not ready or not fresh:
                state = 'Waiting for simulation'
            pose = data.get('pose',(0,None))[1]
            if pose and (not last or now-last[0] >= .4):
                p = pose.position
                if last:
                    speed = 100*math.hypot(p.x-last[1],p.y-last[2])/(now-last[0])
                last = (now,p.x,p.y)
            if status[0]!='idle':
                state = 'Crawl' if status[0]=='sit' and moving else status[0].title()
            view.draw(pose,data.get('joints',(0,None))[1],state,speed)
            clock.tick(25)
    finally:
        if rclpy.ok():
            vel.publish(Twist())


def main():
    rclpy.init()
    node = rclpy.create_node('bori_keyboard')
    launch = subprocess.Popen(['ros2','launch','bori_bringup','bori.launch.py',
                               'mode:=sim','python:='+sys.executable], start_new_session=True)
    try:
        drive(node, launch)
    finally:
        if launch.poll() is None:
            launch.send_signal(signal.SIGINT)
            try:
                launch.wait(timeout=10)
            except subprocess.TimeoutExpired:
                os.killpg(launch.pid, signal.SIGKILL)
                launch.wait()
        pg.quit()
        if pb.isConnected():
            pb.disconnect()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
