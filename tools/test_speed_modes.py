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
        for mods, expected in [([], .16), ([pg.K_RSHIFT], .52), ([pg.K_LCTRL], .08),
                               ([pg.K_RCTRL,pg.K_LSHIFT], .08), ([pg.K_SPACE], 0.)]:
            self.assertEqual(drive.control({pg.K_w,*mods})[1].linear.x, expected)
        self.assertLess(drive.control({pg.K_w,pg.K_q,pg.K_LSHIFT})[1].linear.x,.52)

    def test_native(self):
        node = SimpleNamespace(sim=SimpleNamespace(robot=0), driving=False, blocked=False,
                               deadline=0, mode=None, label=-1, gait=Mock(), vel=Mock())
        with patch('pavlov_mini_pybullet_node.pb') as api:
            api.getBasePositionAndOrientation.return_value = ((0,0,.16),(0,0,0,1))
            api.getEulerFromQuaternion.return_value = (0,0,0)
            for name in ('SHIFT','CONTROL','UP_ARROW','DOWN_ARROW','LEFT_ARROW','RIGHT_ARROW'):
                setattr(api, 'B3G_'+name, getattr(pb,'B3G_'+name))
            api.KEY_IS_DOWN = pb.KEY_IS_DOWN
            for keys, expected in [([ord('w')],.16),([pb.B3G_SHIFT,ord('W')],.52),
                                   ([pb.B3G_CONTROL,pb.B3G_UP_ARROW],.08),([],0.),
                                   ([pb.B3G_SHIFT,pb.B3G_UP_ARROW],.52),([32],0.)]:
                api.getKeyboardEvents.return_value = dict.fromkeys(keys,pb.KEY_IS_DOWN)
                node.vel.reset_mock()
                PavlovMiniPybullet.keys(node)
                node.vel.publish.assert_called_once()
                self.assertEqual(node.vel.publish.call_args.args[0].linear.x,expected)


if __name__ == '__main__':
    unittest.main()
