"""Project ideal parallel rails and cross edges from 3D into a pinhole camera."""
import math
import sys
import unittest
from pathlib import Path
import cv2
import numpy as np

sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'scripts'))
from terrain_view import View, attitude

CONFIG = dict(width=640,height=480,fx=480.,fy=480.,cx=320.,cy=240.,
              distortion=[0.]*5,down_deg=12.,verified=True)


def scene(grade=0, steps=0, pitch=0., roll=0.):
    frame = np.full((480,640,3),40,np.uint8)
    def point(x,y):
        z = x*math.tan(math.radians(grade))-.23
        def rotate(a,b,t):
            return math.cos(t)*a-math.sin(t)*b, math.sin(t)*a+math.cos(t)*b
        x,z = rotate(x,z,pitch)
        y,z = rotate(y,z,-roll)
        x,z = rotate(x,z,math.radians(12))
        return round(320-480*y/x),round(240-480*z/x)
    for y in (-.175,.175):
        cv2.line(frame,point(.28,y),point(2.0,y),(220,)*3,3)
    for i in range(steps):
        x = .4+.11*i
        cv2.line(frame,point(x,-.17),point(x,.17),(230,)*3,3)
    return frame


class TestView(unittest.TestCase):
    def test_views(self):
        for grade,label in [(0,'level'),(6,'uphill'),(-6,'downhill')]:
            for roll,pitch in [(0.,0.),(.07,-.04)]:
                view = View(CONFIG)
                frame = scene(grade,pitch=pitch,roll=roll)
                self.assertEqual(view.analyze(frame,roll,pitch)[0],'unknown')
                view.analyze(frame,roll,pitch)
                kind,value = view.analyze(frame,roll,pitch)
                self.assertEqual(kind,label,(grade,roll,pitch,value))
                self.assertAlmostEqual(value,grade,delta=1.5)
                self.assertEqual(view.analyze(scene(steps=4),0,0)[0],'stairs')
                self.assertEqual(view.analyze(scene(steps=1),0,0)[0],'unknown')
                self.assertEqual(view.analyze(frame*0,0,0)[0],'unknown')
                self.assertEqual(view.analyze(frame[:240],0,0)[0],'unknown')

    def test_calibration(self):
        sys.path.insert(0,str(Path(__file__).resolve().parents[2]/'tools'))
        import calibrate_hp
        K = View(CONFIG).K
        def project(rx,ry,z):
            return cv2.projectPoints(calibrate_hp.GRID,np.array([rx,ry,0.]),
                                     np.array([-4.,-2.,z]),K,np.zeros(5))[0]
        views = [project(x,y,11.+x) for x in (-.4,-.2,.1,.3,.4) for y in (-.3,.1,.3)]
        cfg = calibrate_hp.solve(views,project(math.radians(12),0.,10.),(640,480))
        self.assertAlmostEqual(cfg['down_deg'],12.,delta=.1)
        self.assertAlmostEqual(cfg['fx'],480.,delta=.5)
        self.assertFalse(cfg['verified'])

    def test_invalid(self):
        with self.assertRaises(ValueError):
            View(dict(CONFIG, verified=False))
        with self.assertRaises(ValueError):
            attitude([0.]*4)
        self.assertEqual(attitude([0.,0.,0.,1.]),(0.,0.))


if __name__ == '__main__':
    unittest.main()
