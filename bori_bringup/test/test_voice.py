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
        for i,name in enumerate(('shake','jump','beg','sleep','rest','walk','run','left','right','x','fault')):
            self.assertEqual(c.update(name,'idle',i+2),name)
            self.assertIsNone(c.update(name,'idle',i+2.1))
        self.assertIsNone(c.update('idle','idle',20))

    def test_motion_cooldown(self):
        c = Cues()
        self.assertEqual(c.update('walk','idle',0),'walk')
        self.assertEqual(c.update('run','idle',.1),'run')
        self.assertIsNone(c.update('walk','idle',.15))
        self.assertEqual(c.update('x','idle',.2),'x')
