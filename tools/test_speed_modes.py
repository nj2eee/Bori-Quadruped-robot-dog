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


class Modes(unittest.TestCase):
    def test_dashboard(self):
        for mods, expected in [([], .16), ([pg.K_RSHIFT], .66), ([pg.K_LCTRL], .08),
                               ([pg.K_RCTRL,pg.K_LSHIFT], .08), ([pg.K_SPACE], 0.)]:
            self.assertEqual(drive.control({pg.K_w,*mods})[1].linear.x, expected)
        self.assertLess(drive.control({pg.K_w,pg.K_q,pg.K_LSHIFT})[1].linear.x,.66)

    def test_native(self):
        node = SimpleNamespace(sim=SimpleNamespace(robot=0), action="", driving=False, blocked=False,
                               deadline=0, mode=None, label=-1, gait=Mock(), vel=Mock())
        with patch('pavlov_mini_pybullet_node.pb') as api:
            api.getBasePositionAndOrientation.return_value = ((0,0,.16),(0,0,0,1))
            api.getEulerFromQuaternion.return_value = (0,0,0)
            for name in ('SHIFT','CONTROL','UP_ARROW','DOWN_ARROW','LEFT_ARROW','RIGHT_ARROW'):
                setattr(api, 'B3G_'+name, getattr(pb,'B3G_'+name))
            api.KEY_IS_DOWN = pb.KEY_IS_DOWN
            api.KEY_WAS_TRIGGERED = pb.KEY_WAS_TRIGGERED
            for keys, expected in [([ord('w')],.16),([pb.B3G_SHIFT,ord('W')],.66),
                                   ([pb.B3G_CONTROL,pb.B3G_UP_ARROW],.08),([],0.),
                                   ([pb.B3G_SHIFT,pb.B3G_UP_ARROW],.66),([32],0.)]:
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
