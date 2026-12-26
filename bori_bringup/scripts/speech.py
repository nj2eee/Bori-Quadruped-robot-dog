#!/usr/bin/env python3
"""Offline HP Webcam 1300 listener. No retained audio or free-text ROS messages."""
import json
import os
from pathlib import Path
import select
import subprocess
import time

COMMANDS = {
    'come forward': 'forward', 'turn left': 'left', 'turn right': 'right',
    'sit': 'sit', 'sit down': 'sit', 'stand up': 'stand',
    'shake hands': 'shake', 'dance': 'dance', 'beg': 'beg',
    'find the ball': 'ball', 'leave the ball': 'leave',
    'walk forward': 'walk', 'move backward': 'back',
    'move left': 'strafe_left', 'move right': 'strafe_right',
    'turn around': 'around', 'look up': 'lookup', 'go to rest': 'sit',
    'good morning': 'morning', 'hello bore e': 'hello', 'hello bo ree': 'hello',
    'be quiet': 'quiet', 'speak': 'speak', 'play dead': 'dead', 'stop': 'stop',
}
# The small English model lacks the proper noun Bori.
WAKE = ('hey bore e', 'hey bo ree')
GRAMMAR = [*WAKE, *COMMANDS, 'hey alexa', 'hey siri', '[unk]',
           # Rejection phrases prevent forced matches to similar active commands.
           'wake up', 'good boy', 'go to sleep']


class Gate:
    def __init__(self):
        self.until = 0.

    def parse(self, phrase, now):
        armed = now < self.until
        self.until = 0.
        for prefix in WAKE:
            if phrase == prefix:
                self.until = now + 5.
                return 'listen'
            if phrase.startswith(prefix + ' '):
                return COMMANDS.get(phrase[len(prefix)+1:])
        if armed or phrase == 'stop' or COMMANDS.get(phrase) == 'hello':
            return COMMANDS.get(phrase)


class Decoder:
    def __init__(self):
        import vosk
        vosk.SetLogLevel(-1)
        path = Path.home()/'.local/share/bori/vosk-model-small-en-us-0.15'
        model = vosk.Model(str(path))
        self.rec = vosk.KaldiRecognizer(model, 16000, json.dumps(GRAMMAR))
        self.rec.SetWords(True)
        self.gate = Gate()
        self.stopped = False

    def feed(self, pcm):
        if not self.rec.AcceptWaveform(pcm):
            if not self.stopped and json.loads(self.rec.PartialResult())['partial'] == 'stop':
                self.stopped = True
                return self.gate.parse('stop', time.monotonic())
            return None
        result = json.loads(self.rec.Result())
        if self.stopped:
            self.stopped = False
            return None
        phrase = result['text']
        if not phrase:
            return None
        if any(w['conf'] < .75 for w in result.get('result', [])):
            phrase = ''
        return self.gate.parse(phrase, time.monotonic())


def main():
    import rclpy
    from rclpy.duration import Duration
    from rclpy.qos import QoSProfile
    from std_msgs.msg import String
    rclpy.init()
    node = rclpy.create_node('hey_bori')
    pub = node.create_publisher(String, '/bori_sim/speech',
                                QoSProfile(depth=4, lifespan=Duration(seconds=.6)))
    decoder = Decoder()
    device = os.environ.get('BORI_MIC', 'plughw:CARD=H1300,DEV=0')
    args = ['arecord','-q','-D',device,'-t','raw','-c','1','-r','16000','-f','S16_LE']
    with subprocess.Popen(args, stdout=subprocess.PIPE) as mic:
        try:
            pulse = 0.
            while rclpy.ok():
                if not select.select([mic.stdout], [], [], 1.)[0]:
                    raise RuntimeError('Microphone stalled')
                data = os.read(mic.stdout.fileno(), 3200)
                if not data:
                    raise RuntimeError('Check HP USB forwarding and arecord -l')
                if time.monotonic() >= pulse:
                    if not pulse:
                        node.get_logger().info('Listening for Hey BORI on ' + device)
                    pub.publish(String(data='pulse'))
                    pulse = time.monotonic() + .3
                command = decoder.feed(data)
                if command:
                    pub.publish(String(data=command))
                    node.get_logger().info('Speech: ' + command)
        finally:
            mic.terminate()
            if rclpy.ok():
                pub.publish(String(data='offline'))
                node.destroy_node()
                rclpy.shutdown()


if __name__ == '__main__':
    main()
