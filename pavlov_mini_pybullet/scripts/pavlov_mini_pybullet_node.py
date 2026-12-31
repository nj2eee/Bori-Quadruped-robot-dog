#!/usr/bin/env python3
"""ROS 2 interface to the PyBullet Pavlov Mini simulation."""
import os
import signal
from rclpy.signals import SignalHandlerOptions
import time
import pathlib
import tempfile

import numpy as np
import pybullet as pb
import pybullet_data
import rclpy
from ament_index_python.packages import get_package_share_directory
from pavlov_mini_msgs.msg import ContactDetection, Terrain
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped, Twist
from pavlov_mini_msgs.srv import SetGait
from paired_twist import PairedTwist, PavlovLook
from sensor_msgs.msg import Joy, Imu, JointState, LaserScan

from bori_modes import velocity
from ds3218 import Actuators
from terrain_gait import TerrainGait
from terrain import TiltBoard, Course, course_view, checkpoint, CENTER, NAMES, COLORS, PITCH, BASE, TOP
from skills_sim import targets, DURATION, SIT_TIME, PawWake
from std_msgs.msg import String
from std_srvs.srv import SetBool
from pavlov_mini_sim import PavlovMiniSim


class PavlovMiniPybullet(Node):
    def __init__(self):
        super().__init__('pavlov_mini_pybullet_node')
        self.declare_parameter('robot_name', 'pavlov_mini')
        self.declare_parameter('urdf_file', '')
        self.declare_parameter('use_gui', False)
        robot_name = self.get_parameter('robot_name').value
        urdf_file = self.get_parameter('urdf_file').value
        if not urdf_file:
            urdf_file = str(pathlib.Path(get_package_share_directory('pavlov_mini_description')) / 'urdf' / 'pavlov_mini.urdf')
        desc_share = pathlib.Path(get_package_share_directory('pavlov_mini_description'))
        urdf_text = pathlib.Path(urdf_file).read_text()
        urdf_text = urdf_text.replace('package://pavlov_mini_description/', str(desc_share) + '/')
        temp = tempfile.NamedTemporaryFile(mode='w', suffix='.urdf', prefix='pavlov_mini_ros2_', delete=False)
        temp.write(urdf_text)
        temp.close()
        self._temp_urdf = pathlib.Path(temp.name)
        gui = bool(self.get_parameter('use_gui').value)
        self.mobile = None
        mobile = robot_name == 'bori_sim' and os.getenv('BORI_MOBILE') == '1'
        self.mobile_gui = mobile and gui
        self.drive = mobile or gui and robot_name == 'bori_sim' and os.getenv('BORI_KEYS') == '1'
        client = (pb.connect(pb.GUI, options='--width=960 --height=640') if self.drive and gui
                  else pb.connect(pb.GUI if gui else pb.DIRECT))
        if client < 0:
            raise RuntimeError('PyBullet connection failed')
        pb.setAdditionalSearchPath(pybullet_data.getDataPath())
        pb.setTimeStep(1/240)
        pb.setGravity(0.0, 0.0, -9.8)
        self.ground = pb.loadURDF('plane.urdf', [0.0, 0.0, 0.0])
        world_path = pathlib.Path(get_package_share_directory('pavlov_mini_pybullet')) / 'worlds' / 'room.urdf'
        if world_path.exists() and self.declare_parameter('room',robot_name != 'bori_sim').value:
            pb.loadURDF(str(world_path), [0.0, 0.0, 0.0], useFixedBase=True)
        pb.changeDynamics(self.ground, -1, lateralFriction=1.0, spinningFriction=0.01, rollingFriction=0.01)
        self.sim = PavlovMiniSim(str(self._temp_urdf), [0.0, 0.0, 0.17], [0.0, 0.0, 0.0], self.ground, self.get_logger())
        self.twist = None
        self.look = self.declare_parameter('pavlov_look',False).value
        self.autoplay = self.look
        if self.declare_parameter('twist_test',False).value:
            if robot_name != 'bori_sim' or os.getenv('BORI_COURSE') == '1':
                raise ValueError('Twist test requires the isolated flat simulator')
            if self.look:
                pkg = pathlib.Path(get_package_share_directory('gait_control_ros2'))
                self.twist = PavlovLook(pkg/'sequences/no.sequence')
            else:
                self.twist = PairedTwist()
            self.joy_seen = False
            self.rest_pressed = False
            self.hold_stop = False
            pb.setPhysicsEngineParameter(numSubSteps=self.twist.SUBSTEPS)
            self.create_subscription(Joy,'/bori_sim/twist_joy',self.sticks,1)
        self.course = None
        if self.drive and os.getenv('BORI_COURSE') == '1':
            pb.configureDebugVisualizer(pb.COV_ENABLE_RENDERING,0)
            self.course = Course()
            self.view_pub = self.create_publisher(Terrain,'/bori_sim/terrain',1)
            pb.configureDebugVisualizer(pb.COV_ENABLE_RENDERING,1)
            self.sim.supports.update(self.course.surfaces)
            self.station = 1
            pb.changeVisualShape(self.ground,-1,rgbaColor=[.1,.14,.2,1])
            for i,name in enumerate(NAMES):
                pb.addUserDebugText(f'{i+1}   {name}    /    {(i+6)%10}',
                                    [2.05,-i*PITCH,BASE+TOP[i]+.34],COLORS[i],1.25)
        self.motors = None
        self.action = ''
        self.face_preview = self.declare_parameter('face_preview',False).value
        self.idle_since = 0
        self.paw_wake = PawWake()
        self.last_drive_tick = 0
        self.last_contact = [-100]*4
        if robot_name == 'bori_sim':
            self.motors = Actuators(self.sim,
                self.declare_parameter('servo_voltage',6.).value,
                self.declare_parameter('mass_kg',2.5).value,
                self.declare_parameter('balance',True).value)
            self.create_service(SetGait,'/bori_sim/trick',self.trick)
            self.status = self.create_publisher(String,'/bori_sim/action',1)
            self.create_subscription(Twist,'/bori_sim/guarded_vel',self.intent,1)
            self.turn_until = 0
            self.rest = targets(self.motors.joints,'shake',0.)
        if self.drive:
            pb.configureDebugVisualizer(pb.COV_ENABLE_GUI, 0)
            pb.configureDebugVisualizer(pb.COV_ENABLE_KEYBOARD_SHORTCUTS, 0)
            pb.changeVisualShape(self.sim.robot, -1, rgbaColor=[.95,.39,.08,1])
            self.vel = self.create_publisher(Twist, '/bori_sim/vel_cmd', 1)
            self.gait = self.create_client(SetGait, '/bori_sim/set_gait')
            self.walk = None
            self.driving = False
            self.blocked = False
            self.deadline = 0.
            self.camera = 'follow'
            self.notice_until = 0.
            self.label = -1
            self.mode = None
            if self.twist:
                pb.configureDebugVisualizer(pb.COV_ENABLE_SHADOWS,0)
                if self.look:
                    pb.resetDebugVisualizerCamera(.62,72,-34,[0,0,.13])
                else:
                    pb.resetDebugVisualizerCamera(.54,0,-78,[0,0,.12])
            if not self.course and not self.twist:
                self.create_subscription(String,'/bori_sim/motion_guard',self.guard_update,10)
                # Load OpenCV and upload the mesh before IMU publication begins.
                from ball_sim import BallSim
                self.ball = BallSim()
                self.ball.prepare()
                self.spoken = None
                self.voice_ball = False
                self.mic_until = 0.
                if mobile or os.getenv('BORI_SPEECH') == '1':
                    self.feedback = self.create_publisher(String,'/bori_sim/speech_feedback',4)
                    if not mobile:
                        self.create_subscription(String,'/bori_sim/speech',self.speech,4)
                self.demo_pending = os.getenv('BORI_BALL_DEMO') == '1'
                self.create_service(SetBool,'/bori_sim/track_ball',self.track_service)
            self.keyboard = self.create_timer(.04, self.keys)
        if self.course:
            self.board = TiltBoard()
            self.sim.supports.add(self.board.body)
            self.adaptive = TerrainGait(self.motors)
            self.reposition(1)
        self.joint_state = JointState()
        self.joint_state.name = self.sim.getRevoluteJointNames()
        self.contact_msg = ContactDetection()
        self.joint_pub = self.create_publisher(JointState, f'/{robot_name}/joints_state', 10)
        self.imu_pub = self.create_publisher(Imu, f'/{robot_name}/imu_data', 10)
        self.contact_pub = self.create_publisher(ContactDetection, f'/{robot_name}/contact_detection', 10)
        self.scan_pub = self.create_publisher(LaserScan, '/scan', 10)
        self.control_sub = self.create_subscription(JointState, f'/{robot_name}/joints_control', self.on_joint_control, 10)
        self.truth = self.create_publisher(PoseStamped, f'/{robot_name}/ground_truth', 10)
        self.started = False
        if self.twist:
            self.requested = self.twist.joints(self.motors)
            for i,a in zip(self.motors.ids,self.requested):
                pb.resetJointState(self.sim.robot,i,a)
            self.started = True
        if mobile:
            from mobile_pilot import MobilePilot
            self.autoplay = False
            self.mobile = MobilePilot(self)
        self.tick = 0
        self.last_physics = time.monotonic()
        self.physics_budget = 0.
        self.timer = self.create_timer(1/240, self.physics_timer)
        if self.motors and not self.twist:
            self.rest_deadline = None
            self.rest_activity = None
            self.create_timer(.1, self.auto_rest)
        self.get_logger().info(f'PyBullet simulation running in {"GUI" if gui else "DIRECT"} mode')

    def sticks(self,msg):
        if not self.joy_seen:
            self.twist.stop()
            self.joy_seen = True
        age = (self.get_clock().now().nanoseconds - msg.header.stamp.sec*10**9
               - msg.header.stamp.nanosec)*1e-9
        if not 0 <= age <= self.twist.TIMEOUT:
            self.twist.stop()
            return
        # SDL east face button (B / Circle). Autorepeat must not toggle again.
        pressed = len(msg.buttons)>1 and bool(msg.buttons[1])
        if pressed and not self.rest_pressed and not self.hold_stop and sum(msg.buttons)==1:
            self.autoplay = False
            self.twist.toggle_rest()
        self.rest_pressed = pressed
        if self.hold_stop or any(msg.buttons):
            self.twist.stop()
            return
        if self.look and self.twist.elapsed is not None:
            if len(msg.axes)<4 or not all(abs(v)<=.12 for v in msg.axes[:4]):
                self.twist.stop()
            return
        self.twist.sample(msg.axes,time.monotonic())

    def twist_keys(self,down,events):
        self.hold_stop = 32 in down
        if self.hold_stop:
            self.autoplay = False
            self.twist.stop()
        elif (events.get(ord('t'),0) | events.get(ord('T'),0)) & pb.KEY_WAS_TRIGGERED:
            self.autoplay = False
            self.twist.toggle_rest()
        elif self.twist.posture_locked:
            self.twist.stop()
        elif self.look and self.twist.elapsed is not None:
            if down.intersection((ord('z'),ord('x'))):
                self.twist.stop()
        elif self.look and events.get(ord('l'),0) & pb.KEY_WAS_TRIGGERED and self.tick>=240:
            self.twist.play()
        elif not self.joy_seen:
            sign = int(ord('z') in down)-int(ord('x') in down)
            self.twist.sample([sign,0,-sign,0],time.monotonic())
        label = 'Oppose sticks' if self.joy_seen else 'Z / X paired twist'
        if not self.twist.ready:
            label = 'Center sticks' if self.joy_seen else 'Release keys'
        elif self.twist.target:
            label = 'Twist left' if self.twist.target > 0 else 'Twist right'
        if self.look:
            if self.twist.elapsed is not None:
                label = 'Pavlov   |   Space to center'
            else:
                label += '   |   L replay'
        if self.twist.resting:
            label = 'Resting   |   T / B stand' if self.twist.lowering == 1 else 'Settling'
        elif self.twist.posture_locked:
            label = 'Standing up'
        elif not self.twist.target and self.twist.ready:
            label += '   |   T / B rest'
        # Replacing text synchronizes with the GUI thread. Do it only on changes.
        if label != self.mode:
            self.label = pb.addUserDebugText(label,[-.09,.16,.17],[.05,.1,.2],1.3,
                                             replaceItemUniqueId=self.label)
            self.mode = label

    def intent(self, msg):
        if self.course:
            cmd = (msg.linear.x, msg.linear.y, msg.angular.z)
            self.motion = cmd if np.isfinite(cmd).all() else (0.,0.,0.)
            self.motion_until = time.monotonic()+.35
        if msg.angular.z or msg.linear.y or msg.linear.x < 0:
            self.turn_until = self.tick+96
        if msg.linear.x or msg.linear.y or msg.angular.z:
            self.last_drive_tick = self.idle_since = self.tick

    def check_paw_wake(self):
        seated = (self.action == 'sit' and self.tick-self.start_tick >= SIT_TIME*240
                  and not getattr(self, 'driving', False) and self.tick-self.last_drive_tick >= 144)
        # Bullet can miss a few samples even at rest. Bridge up to 50 ms.
        feet = [self.tick-last <= 12 for last in self.last_contact]
        if self.paw_wake.update(self.tick, feet, seated) and self.supported():
            self.trick(SetGait.Request(gait_filename='stand'), SetGait.Response())

    def auto_rest(self):
        # idle_since is a physics tick. Measure the idle interval in wall time
        # so a slow UTM display cannot stretch the one-minute delay.
        now = time.monotonic()
        if (not self.started or self.action or getattr(self, 'driving', False)
                or (getattr(self,'ball',None) and self.ball.active)
                or (self.course and self.station == 11)):
            self.rest_deadline = None
            return
        if self.rest_deadline is None or self.rest_activity != self.idle_since:
            self.rest_activity = self.idle_since
            self.rest_deadline = now + 60.
            return
        if now >= self.rest_deadline:
            # Same stability checks, preview and controller transition as T.
            response = self.trick(SetGait.Request(gait_filename='sit'),SetGait.Response())
            if response.result:
                self.rest_deadline = None
                self.get_logger().info('Auto-rest after 60 seconds of inactivity')

    def supported(self):
        angles = pb.getEulerFromQuaternion(pb.getBasePositionAndOrientation(self.sim.robot)[1])
        return self.tick-min(self.last_contact) <= 24 and max(map(abs,angles[:2])) <= .12

    def trick(self, req, res):
        name = req.gait_filename
        res.result = False
        if self.twist:
            res.info = 'Stationary twist only'
        elif self.course and self.station == 11:
            res.info = 'Balance test only'
        elif name == 'stand':
            if self.action == 'sit' and self.tick-self.start_tick >= SIT_TIME*240:
                if self.face_preview:
                    self.action = 'prepare:stand'
                    self.status.publish(String(data=self.action))
                    self.begin_at = time.monotonic()+1.
                else:
                    self.action = 'stand'
                    self.start_tick = self.tick
                res.result = True
                res.info = 'stand'
            else:
                res.info = 'Wait until seated'
        elif name not in DURATION and name != 'sit':
            res.info = 'Use sit, stand, shake, beg, jump or dance'
        elif self.action or not self.started or self.tick-self.idle_since < 144:
            res.info = 'Wait for a steady stance'
        elif not self.supported():
            res.info = 'Need level four-foot support'
        else:
            if self.face_preview:
                self.action = 'prepare:' + name
                self.status.publish(String(data=self.action))
                self.begin_at = time.monotonic() + 1.
            else:
                self.action = name
                self.start_tick = self.tick + (-self.tick)%24
            res.result = True
            res.info = name
        return res

    def reposition(self, number):
        self.station = number
        self.action = ''
        self.driving = False
        self.blocked = True
        self.mode = None
        self.vel.publish(Twist())
        self.idle_since = getattr(self,"tick",0)
        self.last_contact = [-100]*4
        self.reset_until = self.idle_since+120
        body = self.sim.robot
        self.board.move(0.)
        self.adaptive.reset()
        self.motors.tick = 0
        self.motion = (0.,0.,0.)
        self.motion_until = self.walk_until = 0.
        if number == 11:
            x,y,z = self.board.center
            pos,q = (x,y,z+.17),(0,0,0,1)
        else:
            pos,q = checkpoint(number)
        pb.resetBasePositionAndOrientation(body,pos,q)
        pb.resetBaseVelocity(body,[0,0,0],[0,0,0])
        for i,a in zip(self.motors.ids,self.rest):
            pb.resetJointState(body,i,a)
        self.motors.heading = None
        self.motors.held = None
        self.motors.roll = self.motors.pitch = self.motors.steer = 0.
        self.turn_until = 0

    def update_camera(self,events,down,pos,yaw):
        for k,flags in events.items():
            if not flags & pb.KEY_WAS_TRIGGERED:
                continue
            if k == ord('c'):
                self.camera = 'follow' if self.camera == 'free' else 'free'
            elif self.course and k == ord('v'):
                self.camera = 'follow' if self.camera == 'map' else 'map'
            elif self.course and ord('0')<=k<=ord('9'):
                self.reposition(k-ord('0') or 10)
                self.camera = 'follow'
            elif self.course and k in (ord('p'),ord('P')):
                self.reposition(11)
                self.camera = 'follow'
            elif self.course and k == ord('r'):
                self.reposition(self.station)
                self.camera = 'follow'
        if self.camera == 'free':
            # Leave the native mouse camera alone unless a camera key is held.
            def pair(a,b):
                return int(ord(a) in down)-int(ord(b) in down)
            orbit,tilt,zoom = pair('o','u'),pair('k','i'),pair('-','=')
            pan,vertical = pair('g','f'),pair('y','n')
            if any((orbit,tilt,zoom,pan,vertical)):
                cam = pb.getDebugVisualizerCamera()
                angle,pitch,distance,target = cam[8:12]
                side = np.array(cam[6])
                target = np.array(target)+.022*distance*(
                    pan*side/np.linalg.norm(side)+vertical*np.array([0,0,1]))
                pb.resetDebugVisualizerCamera(np.clip(distance*1.05**zoom,.15,20),
                    angle+orbit*2,np.clip(pitch+tilt*2,-89,5),target.tolist())
        elif self.camera == 'map':
            pb.resetDebugVisualizerCamera(5.6,22,-49,CENTER)
        elif self.course and self.station == 11:
            pb.resetDebugVisualizerCamera(.79,36,-12,pos)
        elif self.course:
            pb.resetDebugVisualizerCamera(1.18,-67+yaw,-24,
                [pos[0]+.24*np.cos(np.radians(yaw)),pos[1]+.24*np.sin(np.radians(yaw)),pos[2]-.045])
        else:
            if getattr(self,'ball',None) and self.ball.active:
                pb.resetDebugVisualizerCamera(1.32,-62+yaw,-39,
                    [pos[0]+.27*np.cos(np.radians(yaw)),pos[1]+.27*np.sin(np.radians(yaw)),.08])
            else:
                pb.resetDebugVisualizerCamera(.57,32+yaw,-19,[pos[0],pos[1],.1])

    def guard_update(self, msg):
        if self.ball and self.ball.active and (msg.data.endswith('_stop') or msg.data=='cooldown'):
            self.set_tracking(False)
            self.notice = 'Tracking stopped | '+msg.data+' | L to retry when clear'
            self.notice_until = time.monotonic()+3.
            self.get_logger().warning(self.notice)

    def set_tracking(self, enabled):
        if not enabled:
            self.voice_ball = False
            if self.ball:
                self.ball.stop()
            self.vel.publish(Twist())
            self.driving = False
            return True
        if self.ball and self.ball.active:
            return True
        if self.action or not self.started or self.blocked or self.driving or not self.supported():
            self.notice = 'Stand still first (T to stand)'
            self.notice_until = time.monotonic()+2.
            return False
        from ball_sim import BallSim
        if not self.ball:
            self.ball = BallSim()
        if not self.ball.staged:
            self.move_ball()
        self.ball.reset()
        self.ball.active = True
        self.notice_until = 0.
        return True

    def track_service(self, req, res):
        res.success = self.set_tracking(req.data)
        return res

    def move_ball(self):
        pos, q = pb.getBasePositionAndOrientation(self.sim.robot)
        self.ball.place(pos, np.degrees(pb.getEulerFromQuaternion(q)[2]))

    def ball_input(self, events, down, pos, quat):
        def pressed(key):
            return (events.get(ord(key),0) | events.get(ord(key.upper()),0)) & pb.KEY_WAS_TRIGGERED
        active = self.ball and self.ball.active
        manual = any(pressed(k) or ord(k) in down or ord(k.upper()) in down for k in ' wasdqethbjm') or any(
            events.get(k,0) & (pb.KEY_IS_DOWN | pb.KEY_WAS_TRIGGERED) for k in
            (pb.B3G_UP_ARROW,pb.B3G_DOWN_ARROW,pb.B3G_LEFT_ARROW,pb.B3G_RIGHT_ARROW))
        if manual or pressed('l'):
            self.spoken = None
        if active and (manual or self.action or pressed('l')):
            self.set_tracking(False)
            return
        if not active and pressed('l') and not manual:
            self.set_tracking(True)
        if self.ball and pressed('r'):
            self.move_ball()
        if self.ball and self.ball.active:
            key = self.ball.observe(pos,quat,time.monotonic())
            if key in (27,32,ord('l'),ord('L')) or self.ball.result[0]=='Camera fault':
                self.set_tracking(False)
            elif key in (ord('r'),ord('R')):
                self.move_ball()

    def speech(self, msg):
        now = time.monotonic()
        name = msg.data
        if name == 'pulse':
            self.mic_until = now + 1.5
            return
        if name == 'offline':
            self.mic_until = 0.
            if not (self.spoken or self.voice_ball):
                return
            name = 'stop'
        if name == 'stop':
            self.spoken = None
            self.set_tracking(False)
            self.blocked = True
            if self.action.startswith('prepare:'):
                self.action = 'sit' if self.action == 'prepare:stand' else ''
                self.status.publish(String(data=self.action or 'idle'))
        elif now >= self.mic_until:
            return
        elif name == 'leave':
            if self.ball and self.ball.active:
                self.set_tracking(False)
        elif name == 'ball':
            if not self.set_tracking(True):
                return
            self.voice_ball = True
        elif name in ('listen','hello','morning','quiet','speak'):
            self.rest_deadline = None
        elif self.driving or (self.ball and self.ball.active):
            name = 'Stop first'
        elif name in ('forward','walk','back','strafe_left','strafe_right','left','right','around'):
            if self.action or self.blocked or not self.started or not self.supported():
                name = 'Stand still first'
            elif name == 'around' and not self.motors.imu:
                name = 'IMU unavailable'
            else:
                if name == 'around':
                    self.last_heading = pb.getEulerFromQuaternion(self.motors.imu[0])[2]
                    self.turned = 0.
                duration = {'walk':float('inf'), 'around':25.}.get(name, 1.6)
                self.spoken = (now + duration, name)
        elif name in ('stand','sit','shake','dance','beg','dead','lookup'):
            if not (name in ('dead','sit') and self.action == 'sit'):
                pose = 'sit' if name == 'dead' else name
                result = self.trick(SetGait.Request(gait_filename=pose),SetGait.Response())
                if not result.result:
                    name = result.info
        else:
            return
        feedback = ('listen','hello','morning','quiet','speak','dead')
        self.feedback.publish(String(data=name if name in feedback else 'clear'))
        self.notice = 'Voice: ' + name
        self.notice_until = now + 2.
        self.get_logger().info(self.notice)

    def voice_axes(self, now):
        until, name = self.spoken
        if now >= until or now >= self.mic_until or self.action:
            self.spoken = None
            return 0,0,0
        if name == 'around':
            if not self.motors.imu:
                self.spoken = None
                return 0,0,0
            heading = pb.getEulerFromQuaternion(self.motors.imu[0])[2]
            self.turned += (heading-self.last_heading+np.pi) % (2*np.pi)-np.pi
            self.last_heading = heading
            if self.turned >= np.pi-.05:
                self.spoken = None
                return 0,0,0
            return 0,0,1
        return (int(name in ('walk','forward')) - int(name == 'back'),
                int(name == 'strafe_left') - int(name == 'strafe_right'),
                int(name == 'left') - int(name == 'right'))

    def keys(self):
        mobile = getattr(self,"mobile",None)
        pos, quat = pb.getBasePositionAndOrientation(self.sim.robot)
        yaw = np.degrees(pb.getEulerFromQuaternion(quat)[2])
        if mobile:
            mobile.update(pos, quat)
        events = {} if mobile else pb.getKeyboardEvents()
        down = {k for k,v in events.items() if v & pb.KEY_IS_DOWN}
        if getattr(self,'twist',None):
            self.twist_keys(down,events)
            return
        if hasattr(self, 'ball'):
            if (self.spoken or self.voice_ball) and time.monotonic() >= self.mic_until:
                self.speech(String(data='offline'))
            if self.demo_pending and (events or self.tick>300):
                self.demo_pending = False
                if not events:
                    self.set_tracking(True)
            self.ball_input(events,down,pos,quat)
        tracking = getattr(self,'ball',None) and self.ball.active
        if not mobile or self.mobile_gui:
            self.update_camera(events,down,pos,yaw)
        toggle = 'stand' if self.action == 'sit' else 'sit'
        for k, name in ((ord('t'),toggle),(ord('h'),'shake'),(ord('b'),'beg'),(ord('j'),'jump'),(ord('m'),'dance')):
            if (events.get(k,0) | events.get(k-32,0)) & pb.KEY_WAS_TRIGGERED:
                self.notice_until = 0.
                if self.action == 'sit' and name != 'stand':
                    self.notice = 'Press T to stand first'
                    self.notice_until = time.monotonic()+2.
                    continue
                result = self.trick(SetGait.Request(gait_filename=name),SetGait.Response())
                if not result.result:
                    self.notice = result.info
                    self.notice_until = time.monotonic()+2.
                    self.get_logger().warning(result.info)
        down.update(k+32 for k in tuple(down) if 65 <= k <= 90)
        def axis(a, b):
            return int(bool(down.intersection(a))) - int(bool(down.intersection(b)))
        x = axis([ord('w'),pb.B3G_UP_ARROW],[ord('s'),pb.B3G_DOWN_ARROW])
        y = axis([ord('a')],[ord('d')])
        z = axis([ord('q'),pb.B3G_LEFT_ARROW],[ord('e'),pb.B3G_RIGHT_ARROW])
        if getattr(self,'spoken',None):
            if tracking or x or y or z:
                self.spoken = None
            else:
                x, y, z = self.voice_axes(time.monotonic())
        mode, target = velocity(x, y, z, pb.B3G_CONTROL in down,
                                pb.B3G_SHIFT in down and not getattr(self,'spoken',None))
        if mobile and any(mobile.axes):
            x,y,z = mobile.axes
            mode, target = velocity(x,y,z,mobile.speed == 'Slow',mobile.speed == 'Run')
        moving = bool(x or y or z) and self.action in ('','sit')
        if tracking:
            state, forward, turn, _ = self.ball.result
            target = Twist()
            target.linear.x, target.angular.z = forward, turn
            moving = bool(forward or turn)
        if self.course and self.station == 11:
            moving = False
        now = time.monotonic()
        # Refresh only while the voice watchdog or tracker owns motion.
        if tracking:
            self.deadline = now+.35
        elif getattr(self,'spoken',None):
            self.deadline = now+8  # Preserve the held-key limit on manual takeover.
        if not moving:
            self.blocked = False
        if ord(' ') in down or (self.driving and now >= self.deadline):
            self.blocked = True
        if moving and not self.blocked and not self.driving and self.gait.service_is_ready():
            self.walk = self.gait.call_async(SetGait.Request(gait_filename='walk'))
            self.driving = True
            # Limit a held key if the OS sends its release to another window.
            self.deadline = now+(30 if self.course else 8)
        if self.driving or ord(' ') in down:
            msg = Twist()
            if self.blocked or not moving:
                self.driving = False
            elif self.walk.done():
                if self.walk.result().result:
                    msg = target
                elif tracking:
                    self.set_tracking(False)
            self.vel.publish(msg)
        label = 'Release keys' if self.blocked else mode if self.driving else 'Ready'
        label = 'Crawl' if self.action == 'sit' and self.driving else self.action or label
        if self.course:
            if self.station == 11:
                label = 'Balance test | P replay'
            else:
                if label == 'Run':
                    label = 'Terrain walk'
                label = f'{self.station%10}   {NAMES[(self.station-1)%5]}   |   {label}'
        if tracking:
            label = 'Ball: '+state+' | L off   R move'
            if label != self.mode:
                self.get_logger().info(label)
        if mobile:
            self.mode = label
            return
        if self.camera == 'free':
            label += ' | Free camera'
        if label != self.mode:
            self.label = pb.addUserDebugText(label, [0,0,.115], [.05,.1,.2], 1.4,
                                             parentObjectUniqueId=self.sim.robot,
                                             replaceItemUniqueId=self.label)
            self.mode = label

    def on_joint_control(self, message):
        if self.twist:
            return
        names = self.joint_state.name
        if (len(message.name) != 12 or len(message.position) != 12 or
                set(message.name) != set(names) or not np.isfinite(message.position).all()):
            self.get_logger().error('Expected 12 finite named joints')
            return
        targets = dict(zip(message.name, message.position))
        angles = [targets[name] for name in names]
        if not self.started:
            # Start in the controller's standing pose before releasing gravity.
            for idx, angle in zip(self.sim.index_revolute_joints, angles):
                pb.resetJointState(self.sim.robot, idx, angle)
            self.started = True
        if self.motors:
            self.requested = angles
            if max(abs(a-b) for a,b in zip(angles,self.rest)) > .04:
                self.idle_since = self.tick
                self.walk_until = time.monotonic()+.15
        else:
            self.sim.setJointPosition(angles)

    def physics_timer(self):
        # ROS timers coalesce missed callbacks. Recover short scheduling gaps
        # without changing the 240 Hz time step or replaying a long pause.
        now = time.monotonic()
        elapsed = now-self.last_physics
        self.last_physics = now
        if not self.started or elapsed > .025:
            self.physics_budget = 0.
            return
        self.physics_budget = min(3., self.physics_budget+elapsed*240)
        steps = int(self.physics_budget)
        self.physics_budget -= steps
        for _ in range(steps):
            self.step()

    def step(self):
        if not self.started:
            return
        if self.motors:
            self.motors.straight = self.tick >= self.turn_until and self.action in ('','sit')
            command = self.requested
            if self.twist:
                self.motors.straight = False
                if self.tick == 240 and self.autoplay and not self.joy_seen:
                    self.twist.play()
                if self.motors.imu:
                    roll,pitch,_ = pb.getEulerFromQuaternion(self.motors.imu[0])
                    if self.tick < 240 or max(abs(roll),abs(pitch-self.twist.pitch)) > .12:
                        self.twist.stop()
                self.twist.advance(time.monotonic(),1/240)
                self.twist.update_height(1/240)
                self.motors.pitch_reference = self.twist.pitch
                command = self.twist.joints(self.motors)
            if self.action.startswith('prepare:') and time.monotonic() >= self.begin_at:
                # Recheck stance after the preview, before moving any joints.
                rising = self.action == 'prepare:stand'
                if self.supported() and (rising or self.tick-self.idle_since >= 144):
                    self.action = self.action.removeprefix('prepare:')
                    self.start_tick = self.tick
                else:
                    self.action = 'sit' if rising else ''
                    self.get_logger().warning('Cancelled emote: stance changed during preview')
                self.status.publish(String(data=self.action or 'idle'))
            if self.action and not self.action.startswith('prepare:'):
                elapsed = (self.tick-self.start_tick)/240
                if self.action != 'sit' and elapsed >= DURATION.get(self.action,SIT_TIME):
                    self.action = ''
                    self.idle_since = self.tick
                elif self.action != 'sit' or elapsed < SIT_TIME:
                    command = targets(self.motors.joints,self.action,elapsed)
            if self.course and not self.action:
                now = time.monotonic()
                if self.station == 11:
                    self.board.move(self.motors.tick/240)
                # Require fresh velocity and active joint commands from ROS.
                enabled = (self.station != 11 and self.tick >= self.reset_until
                           and now < min(self.motion_until,self.walk_until))
                command = self.adaptive.step(*(self.motion if enabled else (0.,0.,0.)))
            self.motors.step(command,self.action.startswith('prepare:') or self.action in ('','sit','stand'))
            if self.tick%12 == 0:
                self.status.publish(String(data=self.action or 'idle'))
        pb.stepSimulation()
        self.tick += 1
        if self.tick % 2:
            return
        now = self.get_clock().now().to_msg()
        self.joint_state.header.stamp = now
        pos, vel, effort = self.sim.getMotorJointStates()
        self.joint_state.position = list(pos)
        self.joint_state.velocity = list(vel)
        self.joint_state.effort = list(effort)
        self.joint_pub.publish(self.joint_state)
        self.contact_msg.header.stamp = now
        self.contact_msg.feet_stance = [bool(value) for value in self.sim.getFeetContact()]
        for i,touching in enumerate(self.contact_msg.feet_stance):
            if touching:
                self.last_contact[i] = self.tick
        self.contact_pub.publish(self.contact_msg)
        if self.motors:
            self.check_paw_wake()
        if self.course and self.tick % 24 == 0:
            pos, q = pb.getBasePositionAndOrientation(self.sim.robot)
            view = Terrain()
            view.header.frame_id = 'simulated_course'
            view.header.stamp = now
            view.kind = 'level' if self.station == 11 else course_view(pos,pb.getEulerFromQuaternion(q)[2])
            self.view_pub.publish(view)
        position, _, orientation, angular_velocity, acceleration, _ = self.sim.getRobotState()
        imu = Imu()
        imu.header.stamp = now
        imu.header.frame_id = 'base_link'
        imu.orientation.x, imu.orientation.y, imu.orientation.z, imu.orientation.w = orientation
        if self.motors:
            # Publish the same fused orientation and body rates used by the inner loop.
            orientation_imu, angular_velocity = self.motors.imu
            imu.orientation.x, imu.orientation.y, imu.orientation.z, imu.orientation.w = orientation_imu
        imu.angular_velocity.x, imu.angular_velocity.y, imu.angular_velocity.z = angular_velocity
        imu.linear_acceleration.x, imu.linear_acceleration.y, imu.linear_acceleration.z = acceleration
        self.imu_pub.publish(imu)
        pose = PoseStamped()
        pose.header.stamp, pose.header.frame_id = now, 'world'
        pose.pose.position.x, pose.pose.position.y, pose.pose.position.z = position
        o = pose.pose.orientation
        o.x, o.y, o.z, o.w = orientation
        self.truth.publish(pose)
        if self.tick % 24:
            return
        angles, ranges = self.sim.getLidarData()
        scan = LaserScan()
        scan.header.stamp = now
        scan.header.frame_id = 'lidar_link'
        scan.angle_min = float(angles[0])
        scan.angle_max = float(angles[-1])
        scan.angle_increment = float(angles[1] - angles[0]) if len(angles) > 1 else 0.0
        scan.scan_time = 0.1
        scan.time_increment = 0.0
        scan.range_min = 0.01
        scan.range_max = 8.0
        scan.ranges = ranges.tolist()
        if self.mobile:
            self.mobile.scan = [round(float(v),2) if np.isfinite(v) else 8 for v in ranges[::max(1,len(ranges)//90)]]
        scan_pub = self.scan_pub
        scan.intensities = []
        scan_pub.publish(scan)

    def destroy_node(self):
        if self.mobile:
            self.mobile.server.shutdown()
        if getattr(self, 'ball', None):
            self.ball.close()
        try:
            pb.disconnect()
        except Exception:
            pass
        self._temp_urdf.unlink(missing_ok=True)
        super().destroy_node()


def main(args=None):
    # Let an in-flight physics callback finish before invalidating its publishers.
    stopping = False

    def request_stop(signum, frame):
        nonlocal stopping
        stopping = True

    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    previous = {sig: signal.signal(sig, request_stop) for sig in (signal.SIGINT, signal.SIGTERM)}
    node = None
    executor = rclpy.executors.SingleThreadedExecutor()
    try:
        node = PavlovMiniPybullet()
        executor.add_node(node)
        while not stopping and rclpy.ok():
            executor.spin_once(timeout_sec=.05)
    except rclpy.executors.ExternalShutdownException:
        pass
    finally:
        executor.shutdown()
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()
        for sig, handler in previous.items():
            signal.signal(sig, handler)


if __name__ == '__main__':
    main()
