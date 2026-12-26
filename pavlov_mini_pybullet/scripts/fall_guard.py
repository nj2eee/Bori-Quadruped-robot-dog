"""Simulation-only supervisor. Call once per 240 Hz physics step."""
import math

from skills_sim import blend, mix, pose


def attitude(imu):
    """Tilt and projected tilt in degrees, using body-frame rates and world up."""
    (x,y,z,w), (gx,gy,gz) = imu
    # Third row of body-to-world rotation. Unlike Euler roll, tilt stays
    # continuous through a half roll and ignores turning about world vertical.
    a,b,c = 2*(x*z-w*y), 2*(y*z+w*x), 1-2*(x*x+y*y)
    horizontal = math.hypot(a,b)
    tilt = math.degrees(math.atan2(horizontal,c))
    rate = math.degrees((b*gx-a*gy)/max(.01,horizontal))
    return tilt, tilt + .14*max(0., min(rate,360.)), b, math.hypot(gx,gy,gz)


class FallGuard:
    def __init__(self, joints):
        self.joints = joints
        self.stand = self.angles(pose(0,.15))
        self.tuck = self.angles((0.,1.1,-2.2))
        self.state = 'ready'
        self.age = self.risk = self.stable = self.elapsed = 0
        self.sweeps = self.rocks = 0
        self.trigger = None

    def angles(self, left, right=None):
        cmd = [0.]*12
        for leg,ids in self.joints.items():
            for i,v in zip(ids, left if leg.endswith('l') or right is None else right):
                cmd[i] = v
        return cmd

    def phase(self, state):
        self.state = state
        self.age = self.stable = 0

    def update(self, imu, feet, trick=False):
        if self.state == 'assist':
            return self.tuck
        if imu is None and self.state == 'ready':
            return None
        if imu is None or not all(math.isfinite(v) for group in imu for v in group):
            self.phase('assist')
            return self.tuck
        tilt, forecast, side, spin = attitude(imu)
        if self.state == 'ready':
            # Deliberate tricks (especially beg) can pitch far past normal gait.
            hazard = not trick and tilt >= 9 and forecast >= 28
            self.risk = self.risk+1 if hazard else 0
            if self.risk < 6 and tilt < (70 if trick else 36):
                return None
            self.trigger = tilt, forecast
            self.sweeps = self.rocks = self.elapsed = self.risk = 0
            self.phase('brace')

        self.age += 1
        self.elapsed += 1
        if self.elapsed > 240*9:
            self.phase('assist')
            return self.tuck

        if self.state == 'brace':
            self.stable = self.stable+1 if spin < .65 else 0
            if self.age >= 120 and self.stable >= 36:
                if tilt < 15 and sum(feet) >= 3:
                    self.phase('rise')
                elif tilt > 135 and self.rocks < 2:
                    self.rocks += 1
                    self.phase('rock')
                elif abs(side) > .72 and self.sweeps < 2:
                    self.sweeps += 1
                    self.sweep = self.angles((math.copysign(.75,side),1.1,-2.2))
                    self.phase('sweep')
                elif self.age > 240:
                    self.phase('assist')
            return self.tuck

        if self.state == 'rock':
            # Shift support asymmetrically, then fold both legs on the high side.
            # Reclassify from the IMU after settling, never assume it worked.
            # Allow another 62.5 ms of leverage on the one permitted retry.
            if self.age <= (190 if self.rocks == 1 else 205):
                left = (1.5,2.34,-.54) if self.age <= 110 else (.75,2.25,-2.1)
                return self.angles(left,(-.75,2.25,-2.1))
            self.phase('brace')
            return self.tuck

        if self.state == 'sweep':
            if self.age <= 160:
                return self.sweep
            self.phase('brace')
            return self.tuck

        if tilt > 24:
            self.phase('brace')
            return self.tuck
        if self.state == 'rise':
            if self.age >= 180:
                self.phase('verify')
                return self.stand
            return mix(self.tuck,self.stand,blend(self.age,0,180))

        self.stable = self.stable+1 if tilt < 7 and spin < .45 and all(feet) else 0
        if self.stable >= 96:
            self.phase('ready')
        return self.stand
