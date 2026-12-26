#!/usr/bin/env python3
"""ROS audio observer. No motor publishers or changes to system volume."""
from pathlib import Path
import time
import random

CLIPS = {
    'shake':'01-handshake', 'beg':'02-beg', 'jump':'03-jump',
    'dance':'04-dance', 'rest':'05-rest', 'x':'06-lifted',
    'sleep':'07-sleep', 'wake':'08-wake', 'walk':'09-walk',
    'run':'10-run', 'left':'11-left', 'right':'12-right', 'fault':'13-fault',
    'worried':'14-worried', 'coo':'15-coo', 'peep':'16-peep', 'trill':'17-trill'
}
# Relative to the one-second preparation. Beg used to sound at +1.268 s.
EARLY = {'beg': ('beg','beg',.268), 'dance': ('dance','dance',0.),
         'sit': ('rest','rest',0.), 'stand': ('rest','wake',0.)}
MOTION = ('walk', 'run', 'left', 'right')


class Cues:
    def __init__(self, startup_grace=2.):
        self.startup_grace = startup_grace
        self.previous = None
        self.last_move = {}
        self.fault_since = None
        self.started = 0.
        self.action = 'idle'
        self.action_at = float('-inf')
        self.phase = 'waiting'
        self.stood = False
        self.next_chirp = 0.
        self.last_chirp = None

    def activity(self, name, now):
        if name != self.action:
            if self.action != 'prepare:'+name:
                self.phase = 'waiting'
            self.action = name
            self.started = now
            if name in ('sit','prepare:sit'):
                self.stood = False
            elif name in ('stand','prepare:stand'):
                self.stood = True
        self.action_at = now

    def early(self, now):
        name = self.action.removeprefix('prepare:')
        if name not in EARLY or self.phase != 'waiting' or now-self.action_at > .5:
            return None
        face, cue, delay = EARLY[name]
        if self.previous != face:
            return None
        if self.action.startswith('prepare:') and now-self.started < delay:
            return None
        self.phase = 'done'
        return cue

    def contact(self, feet, now):
        if len(feet) != 4 or now-self.action_at > .5:
            return None
        if self.previous in ('fault','x','worried'):
            return None
        if self.action == 'jump':
            # Require support first. Only the first flight and touchdown count.
            if self.phase == 'waiting' and any(feet):
                self.phase = 'ground'
            elif self.phase == 'ground' and not any(feet):
                self.phase = 'air'
                return 'jump'
            elif self.phase == 'air' and any(feet):
                self.phase = 'done'
                return 'landing'
        elif self.phase == 'waiting':
            # Ignore settling chatter before the planned paw lift.
            elapsed = now-self.started
            if self.action == 'shake' and elapsed >= .85 and not feet[0] and all(feet[1:]):
                self.phase = 'done'
                return 'shake'
        return None

    def update(self, state, action, now):
        if state == 'rest_dash':
            state = 'rest'
        if action != self.action:
            self.activity(action,now)
        if state == 'fault' and self.previous is None:
            # Give the contact publisher time to start.
            if self.fault_since is None:
                self.fault_since = now
            if now-self.fault_since < self.startup_grace:
                return None
        old = self.previous
        self.previous = state
        if state in ('look_left','look_right'):
            if state != old and now >= self.next_chirp:
                self.next_chirp = now + random.uniform(14.,30.)
                self.last_chirp = random.choice([s for s in ('peep','coo','trill') if s != self.last_chirp])
                return self.last_chirp
            return None
        if state in ('beg','dance','rest'):
            cue = self.early(now)
            if state == 'rest' and action in ('idle','rest') and old not in ('rest','look_left','look_right','worried','x') and not self.stood:
                return 'rest'
            return cue
        if state in ('shake','jump'):
            return None  # contact callbacks use actual foot transitions
        if state == old:
            return None
        if state == 'dead':
            return 'x'
        if state in ('listening', 'happy'):
            return 'peep' if state == 'listening' else 'trill'
        if state == 'idle':
            wake = old in (None,'sleep') or (old == 'rest' and not self.stood)
            self.stood = False
            return 'wake' if wake else None
        if state in MOTION:
            if now-self.last_move.get(state,float('-inf')) < .45:
                return None
            self.last_move[state] = now
        return state if state in CLIPS else None


def main():
    import os
    os.environ['PYGAME_HIDE_SUPPORT_PROMPT'] = '1'
    import pygame
    import rclpy
    from ament_index_python.packages import get_package_share_directory
    from std_msgs.msg import String
    from pavlov_mini_msgs.msg import ContactDetection

    rclpy.init()
    node = rclpy.create_node('voice')
    node.declare_parameter('volume', .45)
    events = node.create_publisher(String,'audio_event',10)
    cues = Cues(12. if node.get_namespace() == '/bori_sim' else 2.)
    action = 'idle'
    action_at = float('-inf')
    last_face = float('-inf')
    playing = None
    current = None
    samples = {}
    channel = None

    muted = False

    def feedback(msg):
        nonlocal muted, playing
        if msg.data == 'quiet':
            muted = True
            channel.stop()
            touchdown.stop()
            playing = None
            node.get_logger().info('Expression audio muted')
        elif msg.data == 'speak':
            muted = False
            node.get_logger().info('Expression audio enabled')
            play('peep')

    def activity(msg):
        nonlocal action, action_at
        action, action_at = msg.data, time.monotonic()
        cues.activity(action,action_at)

    def contact(msg):
        now = time.monotonic()
        if now-last_face < .3:
            play(cues.contact(msg.feet_stance,now))

    def expression(msg):
        nonlocal last_face, playing
        last_face = time.monotonic()
        active = action if last_face-action_at < .5 else 'idle'
        cue = cues.update(msg.data,active,last_face)
        if playing == 'dance' and (active not in ('prepare:dance','dance') or msg.data != 'dance') and channel.get_busy():
            channel.fadeout(40)
            playing = None
        play(cue)

    def play(cue):
        nonlocal playing
        if cue and not muted and channel and node.get_parameter('volume').value > 0:
            # Never queue outdated sounds behind a warning.
            if playing in ('fault','x') and channel.get_busy() and cue not in ('fault','x'):
                return
            if cue == 'landing' and playing == 'jump':
                # Preserve the rising attack while the second channel hits the ground.
                channel.fadeout(65)
            else:
                channel.stop()
            if cue != 'landing':
                touchdown.stop()
            (touchdown if cue == 'landing' else channel).play(samples[cue])
            playing = cue
            events.publish(String(data=cue))
            node.get_logger().info('Playing '+cue)

    def monitor():
        nonlocal playing, current
        if not channel:
            return
        now = time.monotonic()
        if now-last_face < .3:
            play(cues.early(now))
        level = max(0.,min(1.,node.get_parameter('volume').value))
        if current != level:
            channel.set_volume(level)
            touchdown.set_volume(level)
            current = level
        if playing and (not level or time.monotonic()-last_face > .8):
            channel.stop()
            touchdown.stop()
            playing = None
        if playing and not (channel.get_busy() or touchdown.get_busy()):
            node.get_logger().info('Finished '+playing)
            playing = None

    try:
        folder = Path(get_package_share_directory('bori_bringup'))/'audio'
        pygame.mixer.init(frequency=48000,size=-16,channels=2,buffer=512,allowedchanges=0)
        for key, stem in CLIPS.items():
            samples[key] = pygame.mixer.Sound(str(folder/(stem+'.wav')))
        # Original jump WAV: 240 ms lift, 140 ms silence, 150 ms landing.
        # Mixer data is 48 kHz, signed 16-bit stereo (four bytes per frame).
        raw = samples['jump'].get_raw()
        samples['jump'] = pygame.mixer.Sound(buffer=raw[:11520*4])
        samples['landing'] = pygame.mixer.Sound(buffer=raw[18240*4:])
        channel = pygame.mixer.Channel(0)
        touchdown = pygame.mixer.Channel(1)
        monitor()
        node.get_logger().info(f'Loaded {len(samples)} voice clips on {pygame.mixer.get_init()}')
        node.create_subscription(String,'action',activity,1)
        node.create_subscription(ContactDetection,'contact_detection',contact,10)
        node.create_subscription(String,'expression',expression,1)
        if node.get_namespace() == '/bori_sim':
            node.create_subscription(String,'speech_feedback',feedback,4)
        node.create_timer(.01,monitor)
        rclpy.spin(node)
    except (pygame.error,OSError) as error:
        node.get_logger().error(f'Audio unavailable: {error}')
    except (KeyboardInterrupt,rclpy.executors.ExternalShutdownException):
        pass
    finally:
        pygame.mixer.quit()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
