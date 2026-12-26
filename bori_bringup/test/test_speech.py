import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]/'scripts'))
from speech import Gate, WAKE, COMMANDS
from face_state import Face, eye_pattern
from voice import Cues


class Speech(unittest.TestCase):
    def test_exact_command(self):
        gate = Gate()
        for phrase, action in COMMANDS.items():
            self.assertEqual(gate.parse('hey bore e '+phrase, 1), action)
        for phrase in ('dance','hey alexa dance','hey bore e dance now','hey bore e [unk]'):
            self.assertIsNone(gate.parse(phrase, 2))
        self.assertEqual(gate.parse('stop', 3), 'stop')

    def test_revised_phrases(self):
        gate = Gate()
        for phrase in ('good boy','wake up','go to sleep'):
            self.assertIsNone(gate.parse('hey bore e '+phrase, 1))
            gate.parse('hey bo ree', 2)
            self.assertIsNone(gate.parse(phrase, 3))
        self.assertEqual(gate.parse('hello bore e', 4), 'hello')
        self.assertIsNone(gate.parse('walk forward', 5))
        self.assertEqual(gate.parse('hey bore e walk forward', 6), 'walk')
        self.assertEqual(gate.parse('hey bore e come forward', 7), 'forward')
        self.assertEqual(gate.parse('hey bore e go to rest', 8), 'sit')

    def test_window(self):
        gate = Gate()
        for prefix in WAKE:
            self.assertEqual(gate.parse(prefix, 1), 'listen')
            self.assertEqual(gate.parse('sit down', 5.9), 'sit')
            self.assertIsNone(gate.parse('stand up', 5.95))
            gate.parse(prefix, 7)
            self.assertIsNone(gate.parse('dance', 12))
            gate.parse(prefix, 13)
            gate.parse('stop', 14)
            self.assertIsNone(gate.parse('turn left', 15))

    def test_feedback(self):
        face = Face(0, True)
        face.hear('listen', 1)
        self.assertEqual(face.select(1), 'fault')
        face.contact([True]*4, 1)
        self.assertEqual(face.select(1), 'listening')
        self.assertEqual(eye_pattern('listening'), 'beg')
        cues = Cues()
        self.assertEqual(cues.update('listening','idle',1), 'peep')
        self.assertIsNone(cues.update('listening','idle',1.1))
        face.hear('hello', 1.2)
        self.assertEqual(cues.update(face.select(1.2),'idle',1.2), 'trill')
        face.hear('dead', 1.3)
        face.activity('sit', 1.3)
        self.assertEqual(face.select(1.3), 'dead')
        face.contact([False]*4, 1.4)
        face.contact([False]*4, 1.65)
        face.contact([False]*4, 1.9)
        self.assertEqual(face.select(2), 'x')
