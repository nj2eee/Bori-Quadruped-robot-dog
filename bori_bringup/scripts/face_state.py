"""Expression priorities. Times are monotonic arrival times in seconds."""
import random

SLEEP_AFTER = 300.
TRICKS = ('beg', 'dance', 'jump', 'shake', 'lookup')


def eye_pattern(state):
    # Reuse the installed Black Pill's static bars without sending a jump event to ROS.
    return {'rest_dash':'jump', 'listening':'beg', 'happy':'rest', 'dead':'x', 'lookup':'beg'}.get(state, state)


class Face:
    def __init__(self, now, simulation=False):
        self.timeout = .8 if simulation else .3
        self.contact_at = self.action_at = self.motion_at = float('-inf')
        self.idle_since = now
        self.air_since = None
        self.resting = False
        self.next_look = self.look_until = now
        self.direction = None
        self.motion_seen = float('-inf')
        self.worry_until = now
        self.action = self.motion = 'idle'
        self.rest = False
        self.hold_until = now
        self.held = 'idle'

        self.reply_until = now
        self.play_dead = False

    def hear(self, event, now):
        if event == 'pulse':
            return
        self.reply_until = now
        self.play_dead = event == 'dead'
        if event in ('listen','hello','morning'):
            self.reply = 'listening' if event == 'listen' else 'happy'
            self.reply_until = now + (5. if event == 'listen' else 1.5)
            self.idle_since = now

    def contact(self, feet, now):
        if len(feet) != 4:
            self.contact_at = float('-inf')
            self.air_since = None
            return
        if any(feet):
            self.air_since = None
        elif self.air_since is None or now-self.contact_at > .3:
            self.air_since = now
        self.contact_at = now

    def activity(self, name, now):
        # Start once on the falling edge, never on repeated idle heartbeats.
        if name == 'idle' and self.action != 'idle' and now-self.action_at <= .5:
            if self.action in TRICKS or self.action in ('rest','stand','sit'):
                self.held = self.action if self.action in TRICKS else 'rest'
                self.hold_until = now + 1.
        elif name != 'idle':
            self.hold_until = now
        self.action, self.action_at = name, now

    def terrain(self, kind, now):
        if kind in ('stairs','uphill','downhill','bank'):
            self.worry_until = now + 1.

    def watch(self, direction, now):
        if direction in ('left','right'):
            self.direction, self.motion_seen = direction, now

    def resting_face(self, now):
        elapsed = now-self.idle_since
        if 10. <= elapsed < 11.:
            self.look_until = now
            return 'rest_dash'
        if now < self.look_until:
            return self.glance
        noticed = now-self.motion_seen < .6
        if now >= self.next_look or (noticed and now-self.look_until >= 3.):
            side = self.direction if noticed else random.choice(('left','right'))
            self.glance = 'look_' + side
            self.look_until = now + random.uniform(1.2,2.2)
            self.next_look = self.look_until + random.uniform(6.,14.)
            return self.glance
        return 'rest_dash' if elapsed >= 10. else 'rest'

    def velocity(self, x, y, yaw, now):
        prior = self.motion if now-self.motion_at <= .35 else 'idle'
        self.motion_at = now
        if abs(yaw) > .01:
            self.motion = 'left' if yaw > 0 else 'right'
        elif abs(x) > .25:
            self.motion = 'run'
        elif max(abs(x), abs(y)) > .001:
            self.motion = 'walk'
        else:
            self.motion = 'idle'
            if prior != 'idle' and self.action == 'idle':
                self.held = prior
                self.hold_until = now + 1.

    def select(self, now):
        action = self.action if now-self.action_at <= .5 else 'idle'
        action = action.removeprefix('prepare:')
        motion = self.motion if now-self.motion_at <= .35 else 'idle'
        resting = action in ('sit','rest') or (self.rest and action == 'idle')
        if self.action == 'prepare:sit' or self.resting != resting or action not in ('idle','sit','rest') or motion != 'idle':
            self.idle_since = self.look_until = now
            self.next_look = now + random.uniform(12.,16.)
        self.resting = resting
        if now-self.contact_at > self.timeout or action == 'fault':
            self.idle_since = now
            return 'fault'
        if self.air_since is not None and self.contact_at-self.air_since >= .5:
            return 'x'
        if motion != 'idle' or action == 'stand':
            self.play_dead = False
        if now < self.reply_until and now >= self.worry_until and action not in TRICKS:
            return self.reply
        if self.play_dead and action == 'sit' and self.action == 'sit' and now >= self.worry_until:
            return 'dead'
        if now-self.idle_since >= SLEEP_AFTER:
            return 'sleep'
        if now < self.worry_until:
            return 'worried'
        if action in TRICKS:
            return action
        if motion != 'idle':
            return motion
        if resting:
            return self.resting_face(now)
        if action == 'stand':
            return 'rest'
        if action == 'idle' and now < self.hold_until:
            return self.held
        return 'idle'
