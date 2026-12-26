import sys
import unittest
from pathlib import Path
import cv2
import numpy as np

sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'pavlov_mini_pybullet/scripts'))
from ball_tracker import Tracker, detect


def image(x=120, radius=12, color=(0,225,255)):
    frame = np.zeros((180,240,3),np.uint8)
    cv2.circle(frame,(x,90),radius,color,-1)
    return frame


class BallTest(unittest.TestCase):
    def setUp(self):
        self.tracker = Tracker()
        self.time = 0.

    def step(self,frame):
        self.time += .1
        return self.tracker.update(frame,self.time,self.time)

    def test_smiley(self):
        frame = image(radius=25)
        for x in (112,128):
            cv2.circle(frame,(x,84),3,(0,0,0),-1)
        cv2.ellipse(frame,(120,93),(14,9),0,0,180,(0,0,0),2)
        self.assertIsNotNone(detect(frame))
        self.assertEqual(self.step(frame)[:3],('Close - stopped',0.,0.))

    def test_search_and_loss(self):
        empty = image(color=(0,0,255))
        cv2.rectangle(empty,(20,10),(30,160),(0,255,255),-1)
        self.assertIsNone(detect(empty))
        self.assertEqual(self.step(image())[1],0.)
        self.assertGreater(self.step(image())[1],0.)
        self.assertEqual(self.step(empty)[1:3],(0.,0.))
        for _ in range(100):
            result = self.step(empty)
        self.assertEqual(result[:2],('Search',0.))
        self.assertGreater(result[2],0.)

    def test_both_directions(self):
        for x,sign in ((55,1),(185,-1)):
            self.step(image(x))
            _,speed,turn,_ = self.step(image(x))
            self.assertEqual(speed,0.)
            self.assertGreater(sign*turn,0.)

    def test_hysteresis(self):
        self.step(image(radius=23))
        self.assertEqual(self.step(image(radius=20))[1],0.)
        self.assertGreater(self.step(image(radius=16))[1],0.)

    def test_stale_feed(self):
        self.step(image())
        for frame,t in ((None,.2),(image(),.1),(image(),-.5)):
            self.assertEqual(self.tracker.update(frame,t,.2)[:3],('Camera fault',0.,0.))


if __name__=='__main__':
    unittest.main()
