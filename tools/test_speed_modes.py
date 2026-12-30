"""Test keyboard events without transmitting any ROS messages."""
from pathlib import Path
import sys
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

import pygame as pg
import pybullet as pb
import drive
sys.path.insert(0, str(Path(__file__).resolve().parents[1]/'pavlov_mini_pybullet/scripts'))
from pavlov_mini_pybullet_node import PavlovMiniPybullet
from skills_sim import PawWake
from paired_twist import PairedTwist, PavlovLook
from ament_index_python.packages import get_package_share_directory


class Modes(unittest.TestCase):
    def test_bounded_physics_catchup(self):
        node = SimpleNamespace(last_physics=0., physics_budget=0., step=Mock(), started=True)
        with patch('pavlov_mini_pybullet_node.time.monotonic', side_effect=[.009, .029, .2]):
            PavlovMiniPybullet.physics_timer(node)
            self.assertEqual(node.step.call_count, 2)
            PavlovMiniPybullet.physics_timer(node)
            self.assertEqual(node.step.call_count, 5)
            PavlovMiniPybullet.physics_timer(node)
            self.assertEqual(node.step.call_count, 5)
            self.assertEqual(node.physics_budget, 0.)

    def test_tracking_guard_shutdown(self):
        for state in ('imu_stop', 'pack_stop', 'contact_stop', 'cooldown'):
            node = SimpleNamespace(ball=Mock(active=True), vel=Mock(), driving=True,
                                   voice_ball=True, get_logger=Mock())
            node.set_tracking = lambda flag: PavlovMiniPybullet.set_tracking(node, flag)
            PavlovMiniPybullet.guard_update(node, SimpleNamespace(data=state))
            node.ball.stop.assert_called_once()
            self.assertFalse(node.driving or node.voice_ball)
            self.assertEqual(node.vel.publish.call_args.args[0].angular.z, 0.)

    def test_speech_timeout(self):
        node = SimpleNamespace(ball=None, action='', driving=False, blocked=False,
                               started=True, supported=lambda: True, mic_until=0.,
                               spoken=None, voice_ball=False, get_logger=Mock(),
                               vel=Mock(), status=Mock(), feedback=Mock())
        node.set_tracking = lambda enabled: PavlovMiniPybullet.set_tracking(node,enabled)
        def send(command):
            PavlovMiniPybullet.speech(node, SimpleNamespace(data=command))
        with patch('pavlov_mini_pybullet_node.time.monotonic',return_value=5.) as clock:
            send('forward')
            self.assertIsNone(node.spoken)
            send('pulse')
            send('forward')
            self.assertEqual(node.spoken, (6.6,'forward'))
            send('offline')
            self.assertIsNone(node.spoken)
            self.assertEqual(node.vel.publish.call_args.args[0].linear.x,0.)
            node.ball = Mock(active=True)
            node.voice_ball = True
            send('offline')
            node.ball.stop.assert_called_once()
            self.assertFalse(node.voice_ball)
            node.action = 'prepare:stand'
            send('stop')
            self.assertEqual(node.action,'sit')
            send('pulse')
            clock.return_value = 7.
            send('dance')
            self.assertEqual(node.action,'sit')

    def test_voice_axes(self):
        n = SimpleNamespace(mic_until=100., action='')
        for name, expected in [('back',(-1,0,0)), ('strafe_left',(0,1,0)),
                               ('strafe_right',(0,-1,0)), ('left',(0,0,1)), ('right',(0,0,-1))]:
            n.spoken = (1.6,name)
            self.assertEqual(PavlovMiniPybullet.voice_axes(n,1.),expected)
            self.assertEqual(PavlovMiniPybullet.voice_axes(n,1.61),(0,0,0))
        n.spoken = (float('inf'),'walk')
        self.assertEqual(PavlovMiniPybullet.voice_axes(n,90.),(1,0,0))
        self.assertEqual(PavlovMiniPybullet.voice_axes(n,100.),(0,0,0))
        self.assertIsNone(n.spoken)

    def test_half_turn_crosses_pi(self):
        n = SimpleNamespace(mic_until=10., action='', spoken=(25.,'around'),
                            last_heading=3., turned=0., motors=SimpleNamespace())
        for yaw in (-3.,-2.,-1.,-.15):
            n.motors.imu = (pb.getQuaternionFromEuler([0,0,yaw]),None)
            axes = PavlovMiniPybullet.voice_axes(n,1.)
            self.assertEqual(axes,(0,0,int(yaw < -.2)))
        self.assertIsNone(n.spoken)

    def test_paw_stand(self):
        def gesture(raised, duration=72, driving=False, level=True):
            node = SimpleNamespace(action='sit', tick=480, start_tick=0,
                                   paw_wake=PawWake(), last_contact=[0]*4, driving=driving, last_drive_tick=0,
                                   twist=None, course=False, face_preview=True, status=Mock(),
                                   supported=lambda: level)
            node.trick = lambda req,res: PavlovMiniPybullet.trick(node,req,res)
            def feed(feet, ticks):
                for _ in range(0,ticks,2):
                    node.tick += 2
                    for i,touch in enumerate(feet):
                        if touch:
                            node.last_contact[i] = node.tick
                    PavlovMiniPybullet.check_paw_wake(node)
            feed([True]*4,144)
            feed(raised,duration)
            feed([True]*4,24)
            self.assertEqual(node.action,'sit')
            feed([True]*4,24)
            return node.action

        for foot in range(4):
            raised = [i != foot for i in range(4)]
            self.assertEqual(gesture(raised),'prepare:stand' if foot < 2 else 'sit')
            self.assertEqual(gesture(raised,20),'sit')
            self.assertEqual(gesture(raised,driving=True),'sit')
            self.assertEqual(gesture(raised,level=False),'sit')
        self.assertEqual(gesture([False]*4),'sit')
        self.assertEqual(gesture([False,False,True,True]),'sit')

    def test_auto_rest(self):
        node = SimpleNamespace(started=True, action='', course=None, driving=False,
                               idle_since=0, rest_activity=None, rest_deadline=None,
                               trick=Mock(), get_logger=Mock())
        node.trick.return_value.result = True
        with patch('pavlov_mini_pybullet_node.time.monotonic') as clock:
            def update(t):
                clock.return_value = t
                PavlovMiniPybullet.auto_rest(node)
            update(0)
            update(59.9)
            node.idle_since = 1200  # motion resets the countdown
            update(60)
            update(119.9)
            node.trick.assert_not_called()
            update(120)
            node.trick.assert_called_once()
            self.assertEqual(node.trick.call_args.args[0].gait_filename,'sit')
            node.action = 'sit'
            update(250)
            node.action = 'stand'
            update(252)
            node.action = ''
            update(254)
            update(313.9)
            node.trick.assert_called_once()
            node.trick.return_value.result = False  # unstable stance
            update(314)
            node.trick.return_value.result = True
            update(315)
            self.assertEqual(node.trick.call_count,3)

    def test_rest_during_replay(self):
        path = Path(get_package_share_directory('gait_control_ros2'))/'sequences/no.sequence'
        for motion in (PairedTwist(), PavlovLook(path)):
            look = isinstance(motion,PavlovLook)
            node = SimpleNamespace(twist=motion, look=look, joy_seen=False, autoplay=True,
                                   tick=500, mode=None, label=-1)
            if look:
                motion.play()
            for k in range(300):
                if not look:
                    motion.sample([0,0,0,0] if not k else [1,0,-1,0],k/240)
                motion.advance(k/240,1/240)
            self.assertGreater(abs(motion.yaw),.03)
            def tap(key):
                PavlovMiniPybullet.twist_keys(node,{ord(key)},{ord(key):pb.KEY_WAS_TRIGGERED})
            with patch('pavlov_mini_pybullet_node.pb.addUserDebugText',return_value=1):
                tap('t')
                self.assertFalse(node.autoplay)
                for k in range(900):
                    motion.advance(2+k/240,1/240)
                    motion.update_height(1/240)
                    if motion.lowering:
                        self.assertLess(max(abs(motion.yaw),abs(motion.pitch)),.0031)
                self.assertEqual(motion.lowering,1.)
                tap('l')
                self.assertTrue(motion.resting)
                if look:
                    self.assertIsNone(motion.elapsed)
                tap('T')
                for _ in range(300):
                    motion.update_height(1/240)
                self.assertFalse(motion.posture_locked)
                self.assertFalse(motion.ready)

    def test_dashboard(self):
        for mods, expected in [([], .16), ([pg.K_RSHIFT], .56), ([pg.K_LCTRL], .08),
                               ([pg.K_RCTRL,pg.K_LSHIFT], .08), ([pg.K_SPACE], 0.)]:
            self.assertEqual(drive.control({pg.K_w,*mods})[1].linear.x, expected)
        self.assertLess(drive.control({pg.K_w,pg.K_q,pg.K_LSHIFT})[1].linear.x,.56)

    def test_camera(self):
        node = SimpleNamespace(camera='follow',course=True,station=1,reposition=Mock())
        def key(letter):
            PavlovMiniPybullet.update_camera(node,{ord(letter):pb.KEY_WAS_TRIGGERED},
                                             {ord(letter)},[0.,0.,.27],0.)
        with patch('pavlov_mini_pybullet_node.pb') as api:
            api.KEY_WAS_TRIGGERED = pb.KEY_WAS_TRIGGERED
            api.getDebugVisualizerCamera.return_value = [0]*6+[(1,0,0),0,0,-30,2,(0,0,0)]
            key('c')
            api.resetDebugVisualizerCamera.assert_not_called()
            for letter in 'uoik-=fgyn':
                key(letter)
            self.assertEqual(api.resetDebugVisualizerCamera.call_count,10)
            key('v')
            self.assertEqual(node.camera,'map')
            key('6')
            node.reposition.assert_called_once_with(6)
            key('p')
            node.reposition.assert_called_with(11)
            self.assertEqual(node.camera,'follow')

    def test_forward_hold(self):
        for confirmed, fast in ((True, False), (True, True), (None, False)):
            node = SimpleNamespace(notice_until=0., camera="follow", course=None,
                sim=SimpleNamespace(robot=0), action="", driving=False, blocked=False,
                deadline=0, mode=None, label=-1, gait=Mock(), vel=Mock(),
                update_camera=Mock(), forward_hold=Mock())
            node.forward_hold.confirmed.return_value = confirmed
            with patch('pavlov_mini_pybullet_node.pb.getBasePositionAndOrientation',
                       return_value=((0,0,.16),(0,0,0,1))), patch(
                       'pavlov_mini_pybullet_node.pb.getKeyboardEvents') as keys, patch(
                       'pavlov_mini_pybullet_node.pb.addUserDebugText'), patch(
                       'pavlov_mini_pybullet_node.time.monotonic') as clock:
                keys.return_value = {ord('w'):pb.KEY_IS_DOWN}
                if fast:
                    keys.return_value[pb.B3G_SHIFT] = pb.KEY_IS_DOWN
                for sec in range(13):
                    clock.return_value = sec
                    PavlovMiniPybullet.keys(node)
                self.assertEqual(node.driving, confirmed is True)
                self.assertEqual(node.vel.publish.call_args.args[0].linear.x,
                                 (.56 if fast else .16) if confirmed else 0.)
                node.forward_hold.confirmed.return_value = False
                PavlovMiniPybullet.keys(node)
                self.assertFalse(node.driving)
                self.assertEqual(node.vel.publish.call_args.args[0].linear.x,0.)
                node.forward_hold.confirmed.return_value = True
                PavlovMiniPybullet.keys(node)
                self.assertFalse(node.driving)
                keys.return_value = {}
                PavlovMiniPybullet.keys(node)
                self.assertFalse(node.blocked)

    def test_native(self):
        node = SimpleNamespace(notice_until=0.,camera="follow", course=None,sim=SimpleNamespace(robot=0), action="", driving=False, blocked=False,
                               deadline=0, mode=None, label=-1, gait=Mock(), vel=Mock())
        node.update_camera = lambda *args: PavlovMiniPybullet.update_camera(node,*args)
        with patch('pavlov_mini_pybullet_node.pb') as api:
            api.getBasePositionAndOrientation.return_value = ((0,0,.16),(0,0,0,1))
            api.getEulerFromQuaternion.return_value = (0,0,0)
            for name in ('SHIFT','CONTROL','UP_ARROW','DOWN_ARROW','LEFT_ARROW','RIGHT_ARROW'):
                setattr(api, 'B3G_'+name, getattr(pb,'B3G_'+name))
            api.KEY_IS_DOWN = pb.KEY_IS_DOWN
            api.KEY_WAS_TRIGGERED = pb.KEY_WAS_TRIGGERED
            for keys, expected in [([ord('w')],.16),([pb.B3G_SHIFT,ord('W')],.56),
                                   ([pb.B3G_CONTROL,pb.B3G_UP_ARROW],.08),([],0.),
                                   ([pb.B3G_SHIFT,pb.B3G_UP_ARROW],.56),([32],0.)]:
                api.getKeyboardEvents.return_value = dict.fromkeys(keys,pb.KEY_IS_DOWN)
                node.vel.reset_mock()
                PavlovMiniPybullet.keys(node)
                node.vel.publish.assert_called_once()
                self.assertEqual(node.vel.publish.call_args.args[0].linear.x,expected)
            node.action = 'sit'
            api.getKeyboardEvents.return_value = {}  # Release Space before driving.
            PavlovMiniPybullet.keys(node)
            api.getKeyboardEvents.return_value = {ord('w'):pb.KEY_IS_DOWN}
            PavlovMiniPybullet.keys(node)
            self.assertGreater(node.vel.publish.call_args.args[0].linear.x,0)
            for key,action in [('h','shake'),('b','beg'),('j','jump'),('t','sit'),('t','stand')]:
                node.action = 'sit' if action == 'stand' else ''
                node.trick = Mock()
                api.getKeyboardEvents.return_value = {ord(key):pb.KEY_WAS_TRIGGERED}
                PavlovMiniPybullet.keys(node)
                node.trick.assert_called_once()
                self.assertEqual(node.trick.call_args.args[0].gait_filename,action)


if __name__ == '__main__':
    unittest.main()
