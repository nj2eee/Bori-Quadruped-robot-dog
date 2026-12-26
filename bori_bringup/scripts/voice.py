#!/usr/bin/env python3
"""ROS audio observer. No motor publishers or changes to system volume."""
from pathlib import Path
import time

CLIPS = {
    'shake':'01-handshake', 'beg':'02-beg', 'jump':'03-jump',
    'dance':'04-dance', 'rest':'05-rest', 'x':'06-lifted',
    'sleep':'07-sleep', 'wake':'08-wake', 'walk':'09-walk',
    'run':'10-run', 'left':'11-left', 'right':'12-right', 'fault':'13-fault'
}
MOTION = ('walk', 'run', 'left', 'right')


class Cues:
    def __init__(self, startup_grace=2.):
        self.startup_grace = startup_grace
        self.previous = None
        self.dancing = False
        self.last_move = {}
        self.fault_since = None

    def update(self, state, action, now):
        # Stars appear before motion and remain afterward. Start on actual motion.
        if state == 'dance' and action != 'dance':
            if action != 'prepare:dance':
                self.dancing = False
            return None
        if action != 'dance':
            self.dancing = False
        if state == 'fault' and self.previous is None:
            # Give the contact publisher time to start.
            if self.fault_since is None:
                self.fault_since = now
            if now-self.fault_since < self.startup_grace:
                return None
        old = self.previous
        self.previous = state
        if state == 'dance':
            if self.dancing:
                return None
            self.dancing = True
            return 'dance'
        if state == old:
            return None
        if state == 'idle':
            return 'wake' if old in (None,'rest','sleep') else None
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

    def activity(msg):
        nonlocal action, action_at
        action, action_at = msg.data, time.monotonic()

    def expression(msg):
        nonlocal last_face, playing
        last_face = time.monotonic()
        active = action if last_face-action_at < .5 else 'idle'
        cue = cues.update(msg.data,active,last_face)
        if playing == 'dance' and (active != 'dance' or msg.data != 'dance') and channel.get_busy():
            channel.fadeout(40)
            playing = None
        if cue and channel and node.get_parameter('volume').value > 0:
            # Never queue outdated sounds behind a warning.
            if playing in ('fault','x') and channel.get_busy() and cue not in ('fault','x'):
                return
            channel.play(samples[cue])
            playing = cue
            events.publish(String(data=cue))
            node.get_logger().info('Playing '+cue)

    def monitor():
        nonlocal playing, current
        if not channel:
            return
        level = max(0.,min(1.,node.get_parameter('volume').value))
        if current != level:
            channel.set_volume(level)
            current = level
        if playing and (not level or time.monotonic()-last_face > .8):
            channel.stop()
            playing = None
        if playing and not channel.get_busy():
            node.get_logger().info('Finished '+playing)
            playing = None

    try:
        folder = Path(get_package_share_directory('bori_bringup'))/'audio'
        pygame.mixer.init(frequency=48000,size=-16,channels=2,buffer=512)
        for key, stem in CLIPS.items():
            samples[key] = pygame.mixer.Sound(str(folder/(stem+'.wav')))
        channel = pygame.mixer.Channel(0)
        monitor()
        node.get_logger().info(f'Loaded {len(samples)} voice clips on {pygame.mixer.get_init()}')
        node.create_subscription(String,'action',activity,1)
        node.create_subscription(String,'expression',expression,1)
        node.create_timer(.05,monitor)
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
