import sys
import unittest
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'scripts'))
from face_state import Face


class FaceTest(unittest.TestCase):
    def test_lift(self):
        f = Face(0)
        self.assertEqual(f.select(0),'fault')
        f.rest = True
        for t in (0,.2,.4,.499,.5,.7):
            f.contact([False]*4,t)
            self.assertEqual(f.select(t),'rest' if t<.5 else 'x')
        f.contact([0,1,0,0],.71)
        self.assertEqual(f.select(.71),'rest')
        self.assertEqual(f.select(1.1),'fault')
        f.contact([False]*4,1.2)
        self.assertEqual(f.select(1.2),'rest')
        f.contact([],1.21)
        self.assertEqual(f.select(1.21),'fault')

    def test_no_extrapolation(self):
        f = Face(0, simulation=True)
        for t in (0,.2,.4):
            f.contact([False]*4,t)
        self.assertEqual(f.select(.6),'idle')
        f.contact([True]*4,.61)
        self.assertEqual(f.select(.62),'idle')
        self.assertEqual(f.select(1.5),'fault')

    def test_emote_window(self):
        for name in ('jump','dance','shake','beg','sit'):
            f = Face(0)
            expected = 'rest' if name == 'sit' else name
            for t in (0,.2,.4,.6,.8,1,1.2):
                f.contact([True]*4,t)
                f.activity(('prepare:' if t<1 else '')+name,t)
                self.assertEqual(f.select(t),expected)
            if name == 'sit':
                f.activity('stand',1.3)
            for t in (1.4,1.6,1.8,2,2.2,2.399,2.4):
                f.contact([True]*4,t)
                f.activity('idle',t)
                self.assertEqual(f.select(t),expected if t < 2.4 else 'idle')

    def test_jump_hold_priority(self):
        f = Face(0)
        f.activity('jump',0)
        f.activity('idle',.1)
        self.assertEqual(f.select(.1),'fault')
        for t in (.2,.4,.6,.8):
            f.contact([False]*4,t)
        self.assertEqual(f.select(.8),'x')
        f.contact([True]*4,.9)
        f.activity('shake',.9)
        self.assertEqual(f.select(.9),'shake')

    def test_motion_stop(self):
        f = Face(0)
        f.velocity(.16,0,0,0)
        for t in (.1,.3,.5,.7,.9,1.099,1.1):
            f.contact([True]*4,t)
            f.velocity(0,0,0,t)
            self.assertEqual(f.select(t),'walk' if t < 1.1 else 'idle')

    def test_activity(self):
        f = Face(0)
        for i,name in enumerate(('left','right','walk','run')):
            f.contact([True]*4,i)
            f.velocity([0,0,.16,.66][i],0,[1,-1,0,0][i],i)
            self.assertEqual(f.select(i),name)
        f.activity('jump',3)
        f.contact([False]*4,3)
        self.assertEqual(f.select(3.1),'jump')
        f.contact([True]*4,4)
        self.assertEqual(f.select(4),'idle')
        f.contact([True]*4,65)
        self.assertEqual(f.select(65),'sleep')
