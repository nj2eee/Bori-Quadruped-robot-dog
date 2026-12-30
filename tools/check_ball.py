"""End-to-end PyBullet/ROS check on a private ROS domain, no physical topics."""
import math
import os
from pathlib import Path
import signal
import subprocess
import sys
import time
from unittest.mock import patch

os.environ.update(ROS_DOMAIN_ID='98', ROS_AUTOMATIC_DISCOVERY_RANGE='LOCALHOST',
                  BORI_KEYS='1', BORI_COURSE='0', BORI_BALL_DEMO='0')
import cv2
import numpy as np
import pybullet as pb
import rclpy
from ament_index_python.packages import get_package_share_directory
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'pavlov_mini_pybullet/scripts'))
from pavlov_mini_pybullet_node import PavlovMiniPybullet

events = {}
views = {}


def capture(title, view):
    global preview
    preview = view


def keyboard():
    keys = events.copy()
    events.clear()
    return keys


def check(n):
    def spin(dt):
        end = time.monotonic()+dt
        while time.monotonic()<end:
            rclpy.spin_once(n,timeout_sec=.01)

    def press(key):
        events[ord(key)] = pb.KEY_IS_DOWN | pb.KEY_WAS_TRIGGERED
        spin(.13)
        assert not events

    def gap():
        points = pb.getClosestPoints(n.sim.robot,n.ball.body,3)
        return min(p[8] for p in points)

    def photo():
        # Ground truth only for external test footage and verification.
        p,q = pb.getBasePositionAndOrientation(n.sim.robot)
        yaw = pb.getEulerFromQuaternion(q)[2]
        eye = [p[0]-.26*math.cos(yaw)-1.31*math.sin(yaw),
               p[1]-.26*math.sin(yaw)+1.31*math.cos(yaw),.67]
        target = [p[0]+.34*math.cos(yaw),p[1]+.34*math.sin(yaw),.09]
        img = pb.getCameraImage(208,120,pb.computeViewMatrix(eye,target,[0,0,1]),
            pb.computeProjectionMatrixFOV(48,520/300,.02,5),renderer=pb.ER_TINY_RENDERER)[2]
        return np.hstack([cv2.resize(cv2.cvtColor(np.asarray(img),cv2.COLOR_RGBA2BGR),(520,300)),preview.copy()])

    # ROS discovery can exceed two seconds on a busy Pi. Wait for the
    # first valid joint sample before timing the actual tracking trial.
    deadline = time.monotonic()+8
    while not n.started and time.monotonic()<deadline:
        spin(.05)
    assert n.started and n.gait.wait_for_service(timeout_sec=5)
    spin(1.)
    press('l')
    assert n.ball.active
    next_photo = 0.
    for run in range(2):
        if run:
            # Move the target outside the FOV without notifying the policy.
            p,q = pb.getBasePositionAndOrientation(n.sim.robot)
            angle = pb.getEulerFromQuaternion(q)[2]+1.35
            pb.resetBasePositionAndOrientation(n.ball.body,
                [p[0]+.91*math.cos(angle),p[1]+.91*math.sin(angle),.035],[0,0,0,1])
        end = time.monotonic()+55
        seen = set()
        while time.monotonic()<end:
            spin(.04)
            state, x, yaw, _ = n.ball.result
            assert n.ball.active and gap() > .01
            if state=='Search':
                assert x==0 and yaw!=0
            snapshot = len(sys.argv)>1 and state not in seen and run==0 and state in ('Search','Approach','Close - stopped')
            if snapshot or (movie and time.monotonic()>=next_photo):
                shot = photo()
                if snapshot:
                    views[state] = shot
                if movie:
                    movie.write(shot)
                    next_photo = time.monotonic()+.10
            seen.add(state)
            if state=='Close - stopped' and 'Approach' in seen:
                assert x==yaw==0
                if movie:
                    stopped = photo()
                    for _ in range(12):
                        movie.write(stopped)
                spin(1.2)
                break
        print('Trial',run+1,seen,'nearest robot-to-ball gap',round(gap(),3),'m',flush=True)
        assert {'Search','Approach','Close - stopped'} <= seen
        assert n.ball.result[0]=='Close - stopped' and .04 < gap() < .45 and not n.driving
    press('r')
    spin(.6)
    assert n.driving
    press(' ')
    assert not n.ball.active and not n.driving
    spin(1)
    press('l')
    assert n.ball.active
    press('l')
    assert not n.ball.active and not n.driving
    print('PASS: automatic reacquisition, stop, Space override and L toggle')
    if len(sys.argv)>1:
        assert cv2.imwrite(sys.argv[1],np.vstack(list(views.values())))


if __name__=='__main__':
    path = Path(get_package_share_directory('pavlov_mini_description'))/'urdf/pavlov_mini.urdf'
    movie = None
    if len(sys.argv)>2:
        movie = cv2.VideoWriter(sys.argv[2],cv2.VideoWriter_fourcc(*'avc1'),10,(920,300))
        assert movie.isOpened()
    proc = subprocess.Popen(['ros2','run','gait_control_ros2','bori_controller','--ros-args',
                             '-p','robot_name:=bori_sim','-p','urdf_path:='+str(path)],
                            start_new_session=True)
    rclpy.init(args=['--ros-args','-p','robot_name:=bori_sim','-p','use_gui:=true'])
    try:
        with patch.object(pb,'GUI',pb.DIRECT), patch.object(pb,'getKeyboardEvents',keyboard), \
             patch.object(cv2,'imshow',capture), patch.object(cv2,'moveWindow'), \
             patch.object(cv2,'destroyWindow'), patch.object(cv2,'waitKey',return_value=-1), \
             patch.object(cv2,'getWindowProperty',return_value=1):
            node = PavlovMiniPybullet()
            try:
                check(node)
            finally:
                node.destroy_node()
    finally:
        if movie:
            movie.release()
        rclpy.try_shutdown()
        if proc.poll() is None:
            os.killpg(proc.pid,signal.SIGINT)
            proc.wait(timeout=6)
