#!/usr/bin/env python3
"""Check DS3218 family allocation without requiring a PyBullet install."""
import importlib.util
from pathlib import Path
import sys
import types
import unittest


fake_bullet = types.ModuleType('pybullet')
fake_bullet.getJointInfo = lambda body, index: [None] * 8 + [-2.0, 2.0]
fake_bullet.getDynamicsInfo = lambda body, index: (1.0, 0.5, [1.0, 1.0, 1.0])
fake_bullet.changeDynamics = lambda *args, **kwargs: None
fake_bullet.VELOCITY_CONTROL = 0
sys.modules.setdefault('pybullet', fake_bullet)

module_path = Path(__file__).resolve().parents[1] / 'pavlov_mini_pybullet/scripts/ds3218.py'
spec = importlib.util.spec_from_file_location('bori_ds3218_models', module_path)
ds3218 = importlib.util.module_from_spec(spec)
spec.loader.exec_module(ds3218)


class Sim:
    robot = 1
    num_joints = 12
    names = [f'{joint}_{leg}' for joint in ('hip1', 'hip2', 'knee')
             for leg in ('fl', 'fr', 'bl', 'br')]
    index_revolute_joints = list(range(12))

    def getRevoluteJointNames(self):
        return self.names


class ActuatorModelTests(unittest.TestCase):
    def test_hybrid_assigns_exactly_one_pro_family_to_four_legs(self):
        for family in ('hip1', 'hip2', 'knee'):
            motors = ds3218.Actuators(Sim(), model='hybrid', pro_joint=family)
            self.assertEqual(motors.joint_models.count('pro'), 4)
            self.assertEqual(motors.joint_models.count('standard'), 8)
            for leg in ('fl', 'fr', 'bl', 'br'):
                self.assertEqual(motors.joint_models[motors.names.index(f'{family}_{leg}')], 'pro')

    def test_default_is_four_pro_knees(self):
        motors = ds3218.Actuators(Sim())
        self.assertEqual([n for n,m in zip(motors.names,motors.joint_models) if m == 'pro'],
                         ['knee_fl','knee_fr','knee_bl','knee_br'])

    def test_homogeneous_model_modes(self):
        self.assertEqual(set(ds3218.Actuators(Sim(), model='standard').joint_models), {'standard'})
        self.assertEqual(set(ds3218.Actuators(Sim(), model='pro').joint_models), {'pro'})

    def test_invalid_hybrid_joint_family_is_rejected(self):
        with self.assertRaises(ValueError):
            ds3218.Actuators(Sim(), model='hybrid', pro_joint='ankle')


if __name__ == '__main__':
    unittest.main()
