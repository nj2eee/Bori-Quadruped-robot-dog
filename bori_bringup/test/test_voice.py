import sys
import unittest
import wave
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'scripts'))
from voice import Cues, CLIPS


class VoiceTest(unittest.TestCase):
    def test_assets(self):
        for cue,stem in CLIPS.items():
            with wave.open(str(ROOT/'audio'/(stem+'.wav'))) as clip:
                self.assertEqual((clip.getnchannels(),clip.getframerate(),clip.getsampwidth()),(1,48000,2))
                self.assertTrue(any(clip.readframes(clip.getnframes())))
                if cue=='dance':
                    self.assertEqual(clip.getnframes(),288000)

    def test_dance_window(self):
        c = Cues()
        for offset in (0,8):
            self.assertIsNone(c.update('dance','prepare:dance',offset))
            self.assertEqual(c.update('dance','dance',offset+1),'dance')
            self.assertIsNone(c.update('dance','dance',offset+4))
            self.assertIsNone(c.update('dance','idle',offset+7))

    def test_cues(self):
        c = Cues()
        self.assertIsNone(c.update('fault','idle',0))
        self.assertEqual(c.update('idle','idle',1),'wake')
        for i,name in enumerate(('sleep','rest','walk','run','left','right','x','fault')):
            self.assertEqual(c.update(name,'idle',i+2),name)
            self.assertIsNone(c.update(name,'idle',i+2.1))
        self.assertIsNone(c.update('idle','idle',20))

    def test_handshake_from_motion_start(self):
        c = Cues()
        self.assertIsNone(c.update('shake','prepare:shake',0))
        self.assertIsNone(c.timed(1))
        c.update('shake','shake',1)
        c.activity('shake',1.9)
        self.assertIsNone(c.contact([0,1,1,1],1.91))
        self.assertIsNone(c.timed(1.999))
        self.assertEqual(c.timed(2),'shake')
        self.assertIsNone(c.timed(2.1))
        c.activity('idle',3)
        c.activity('shake',4)
        c.activity('idle',4.9)
        self.assertIsNone(c.timed(5))

    def test_contact_timing(self):
        c = Cues()
        for name,feet,delay in [('beg',[0,0,1,1],1.4)]:
            self.assertIsNone(c.update(name,'prepare:'+name,0))
            self.assertIsNone(c.update(name,name,1))
            self.assertIsNone(c.contact(feet,1.1))
            c.activity(name,1+delay)
            self.assertEqual(c.contact(feet,1+delay),name)
            self.assertIsNone(c.contact(feet,1.01+delay))

    def test_jump_edges(self):
        c = Cues()
        up,down = [False]*4,[True]*4
        c.update('jump','prepare:jump',0)
        self.assertIsNone(c.contact(up,.05))
        c.update('jump','jump',1)
        self.assertIsNone(c.contact(up,1.1))
        self.assertIsNone(c.contact(down,1.2))
        self.assertEqual(c.contact(up,1.3),'jump')
        self.assertIsNone(c.contact(up,1.32))
        self.assertEqual(c.contact(down,1.35),'landing')
        self.assertIsNone(c.contact(up,1.36))
        self.assertIsNone(c.contact(down,1.38))

    def test_rest_edges(self):
        c = Cues()
        self.assertIsNone(c.update('rest','prepare:sit',0))
        self.assertEqual(c.update('rest','sit',1),'rest')
        self.assertIsNone(c.update('rest','sit',2))
        self.assertEqual(c.update('rest','stand',3),'wake')
        self.assertIsNone(c.update('rest','idle',4))
        self.assertIsNone(c.update('idle','idle',5))

    def test_motion_cooldown(self):
        c = Cues()
        self.assertEqual(c.update('walk','idle',0),'walk')
        self.assertEqual(c.update('run','idle',.1),'run')
        self.assertIsNone(c.update('walk','idle',.15))
        self.assertEqual(c.update('x','idle',.2),'x')
