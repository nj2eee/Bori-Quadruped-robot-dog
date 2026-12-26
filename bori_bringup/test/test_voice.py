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
            self.assertEqual(c.update('dance','prepare:dance',offset),'dance')
            self.assertIsNone(c.update('dance','dance',offset+1))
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

    def test_contact_timing(self):
        c = Cues()
        for name,feet,delay in [('shake',[0,1,1,1],.95)]:
            self.assertIsNone(c.update(name,'prepare:'+name,0))
            self.assertIsNone(c.update(name,name,1))
            self.assertIsNone(c.contact(feet,1.1))
            c.activity(name,1+delay)
            self.assertEqual(c.contact(feet,1+delay),name)
            self.assertIsNone(c.contact(feet,1.01+delay))

    def test_beg_lead(self):
        c = Cues()
        self.assertIsNone(c.update('beg','prepare:beg',0))
        self.assertIsNone(c.early(.267))
        self.assertEqual(c.early(.268),'beg')
        self.assertIsNone(c.update('beg','beg',1))
        self.assertIsNone(c.contact([0,0,1,1],1.3))
        self.assertIsNone(c.update('beg','idle',6))

    def test_worry_and_lift(self):
        c = Cues()
        self.assertEqual(c.update('worried','idle',0),'worried')
        self.assertIsNone(c.update('worried','idle',1))
        self.assertEqual(c.update('x','idle',2),'x')

    def test_rest_chatter(self):
        c = Cues()
        first = c.update('look_left','sit',10)
        self.assertIn(first,('coo','trill','peep'))
        self.assertIsNone(c.update('rest','sit',12))
        self.assertIsNone(c.update('look_right','sit',19))
        self.assertIsNone(c.update('rest','sit',22))
        self.assertNotEqual(first,c.update('look_left','sit',45))
        self.assertEqual(c.update('sleep','sit',300),'sleep')
        self.assertIsNone(c.update('sleep','sit',330))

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
        self.assertEqual(c.update('rest','prepare:sit',0),'rest')
        self.assertIsNone(c.update('rest','sit',1))
        self.assertIsNone(c.update('rest','sit',2))
        self.assertEqual(c.update('rest','prepare:stand',2.1),'wake')
        self.assertIsNone(c.update('rest','stand',3))
        self.assertIsNone(c.update('rest','idle',4))
        self.assertIsNone(c.update('idle','idle',5))

    def test_motion_cooldown(self):
        c = Cues()
        self.assertEqual(c.update('walk','idle',0),'walk')
        self.assertEqual(c.update('run','idle',.1),'run')
        self.assertIsNone(c.update('walk','idle',.15))
        self.assertEqual(c.update('x','idle',.2),'x')
