"""Expression priorities. Times are monotonic arrival times in seconds."""
TRICKS = ('beg', 'dance', 'jump', 'shake')


class Face:
    def __init__(self, now, simulation=False):
        self.timeout = .8 if simulation else .3
        self.contact_at = self.action_at = self.motion_at = float('-inf')
        self.idle_since = now
        self.air_since = None
        self.action = self.motion = 'idle'
        self.rest = False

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
        self.action, self.action_at = name, now

    def velocity(self, x, y, yaw, now):
        self.motion_at = now
        if abs(yaw) > .01:
            self.motion = 'left' if yaw > 0 else 'right'
        elif abs(x) > .25:
            self.motion = 'run'
        elif max(abs(x), abs(y)) > .001:
            self.motion = 'walk'
        else:
            self.motion = 'idle'

    def select(self, now):
        action = self.action if now-self.action_at <= .5 else 'idle'
        motion = self.motion if now-self.motion_at <= .35 else 'idle'
        if action != 'idle' or motion != 'idle' or self.rest or self.air_since is not None:
            self.idle_since = now
        if now-self.contact_at > self.timeout or action == 'fault':
            self.idle_since = now
            return 'fault'
        if self.air_since is not None and self.contact_at-self.air_since >= .5:
            return 'x'
        if action in TRICKS:
            return action
        if motion != 'idle':
            return motion
        if action in ('sit','rest') or self.rest:
            return 'rest'
        return 'sleep' if now-self.idle_since > 60 else 'idle'
