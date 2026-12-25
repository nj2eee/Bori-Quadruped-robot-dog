"""Stationary yaw experiment for the Pavlov Mini PyBullet model only."""
import math


class PairedTwist:
    LIMIT = math.radians(3.8)
    SUBSTEPS = 4
    DEAD = .12
    TIMEOUT = .20

    def __init__(self):
        self.ready = False
        self.expiry = -math.inf
        self.target = self.yaw = self.smooth = self.ramp = 0.

    def stop(self):
        self.ready = False
        self.target = 0.

    def sample(self, axes, now):
        # SDL game_controller_node: horizontal axes positive to the left.
        if now > self.expiry:
            self.stop()
        self.expiry = now + self.TIMEOUT
        if len(axes)<4 or not all(math.isfinite(a) and abs(a)<=1 for a in axes[:4]):
            self.stop()
            return
        front, up, rear, down = axes[:4]
        self.target = 0.
        if max(map(abs,axes[:4])) <= self.DEAD:
            self.ready = True
        elif max(abs(up),abs(down)) > .3:
            self.stop()
        elif self.ready and front*rear < 0:
            # Both ends follow the weaker stick. Never add translation.
            strength = max(0.,min(abs(front),abs(rear))-self.DEAD)/(1-self.DEAD)
            self.target = math.copysign(self.LIMIT*strength,front)

    def advance(self, now, dt):
        if now > self.expiry:
            self.stop()
        # Shared slew limiter and two low-pass stages soften reversals.
        step = math.radians(10)*dt
        self.ramp += max(-step,min(step,self.target-self.ramp))
        alpha = 1-math.exp(-dt/.085)
        self.smooth += alpha*(self.ramp-self.smooth)
        self.yaw += alpha*(self.smooth-self.yaw)
        return self.yaw

    def joints(self, motors):
        # Apply inverse body yaw to four fixed neutral foot locations.
        # Offsets and sagittal links in metres from pavlov_mini.urdf.
        c,s = math.cos(self.yaw),math.sin(self.yaw)
        out = [None]*12
        for leg, indices in motors.joints.items():
            hx = .09170 if leg[0]=='f' else -.09170
            side = 1 if leg[1]=='l' else -1
            lateral = side*.03796
            hy = side*.05355
            fx,fy = hx,hy+lateral
            x,y = c*fx+s*fy-hx, -s*fx+c*fy-hy
            depth = math.sqrt(y*y+.15**2-lateral*lateral)
            roll = math.atan2(y,.15)-math.atan2(lateral,depth)
            upper,lower = .09996,.10000
            cosine = (x*x+depth*depth-upper**2-lower**2)/(2*upper*lower)
            knee = -math.acos(cosine)
            hip = -math.atan2(x,depth)-math.atan2(lower*math.sin(knee),upper+lower*math.cos(knee))
            for i,angle in zip(indices,(roll,hip,knee)):
                lo,hi = motors.limits[i]
                if not math.isfinite(angle) or not lo <= angle <= hi:
                    raise ValueError('Twist exceeds a joint limit')
                out[i] = angle
        if None in out:
            raise ValueError('Incomplete twist command')
        return out
