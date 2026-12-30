"""Stationary yaw experiment for the Pavlov Mini PyBullet model only."""
import math
import bisect
import configparser


class PairedTwist:
    FOOT_OFFSET = .03796
    TRIM_TWIST = True
    pitch = 0.
    LIMIT = math.radians(3.8)
    SUBSTEPS = 4
    DEAD = .12
    TIMEOUT = .20

    def __init__(self):
        self.heading_ref = None
        self.yaw_trim = 0.
        self.resting = False
        self.lowering = 0.
        self.ready = False
        self.expiry = -math.inf
        self.target = self.yaw = self.smooth = self.ramp = 0.

    def stop(self):
        self.ready = False
        self.target = 0.

    @property
    def posture_locked(self):
        return self.resting or self.lowering > 0.

    def toggle_rest(self):
        self.stop()
        self.resting = not self.resting

    def update_height(self, dt):
        # First unwind the commanded body pose, then lower all four hips.
        if self.resting:
            if max(abs(self.yaw),abs(self.pitch),abs(self.ramp),abs(self.smooth)) < .003:
                self.lowering = min(1.,self.lowering+dt/1.2)
        else:
            self.lowering = max(0.,self.lowering-dt/1.2)

    def sample(self, axes, now):
        if self.posture_locked:
            self.stop()
            return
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
        # Apply inverse body yaw and pitch to four fixed neutral foot locations.
        # Offsets and sagittal links in metres from pavlov_mini.urdf.
        yaw = self.yaw
        if self.TRIM_TWIST and getattr(motors, 'imu', None):
            # Correct accumulated foot slip against the initial IMU heading.
            # Learn only near a held endpoint. Keep trim through reversals and fade it on release.
            x,y,z,w = motors.imu[0]
            heading = math.atan2(2*(w*z+x*y),1-2*(y*y+z*z))
            if self.heading_ref is None or (abs(yaw)<.001 and self.target==0):
                self.heading_ref = heading
                self.yaw_trim = 0.
            if abs(yaw)>.06:
                error = math.remainder(self.heading_ref+yaw-heading,2*math.pi)
                self.yaw_trim = max(-.05,min(.05,self.yaw_trim+error*.5/240))
            yaw += self.yaw_trim if self.target else self.yaw_trim*min(1.,abs(yaw)/.06)
        c,s = math.cos(yaw),math.sin(yaw)
        cp,sp = math.cos(self.pitch),math.sin(self.pitch)
        u = self.lowering
        height = .15 - .05*u*u*(3-2*u)
        radius = height + .00279
        out = [None]*12
        for leg, indices in motors.joints.items():
            hx = .09170 if leg[0]=='f' else -.09170
            side = 1 if leg[1]=='l' else -1
            lateral = side*.03796
            hy = side*.05355
            fx,fy = hx,hy+side*self.FOOT_OFFSET
            along = c*fx+s*fy
            x,y = cp*along + sp*radius - hx, -s*fx+c*fy-hy
            drop = cp*radius - sp*along - .00279 if self.pitch else height
            depth = math.sqrt(y*y+drop**2-lateral*lateral)
            roll = math.atan2(y,drop)-math.atan2(lateral,depth)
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


class PavlovLook(PairedTwist):
    """Bounded replay of Pavlov Mini's all-stance no.sequence."""
    FOOT_OFFSET = .045
    TRIM_TWIST = False
    LIMIT = math.radians(12)

    def __init__(self, path):
        super().__init__()
        data = configparser.ConfigParser()
        with open(path) as source:
            data.read_file(source)
        self.times = [0.]
        self.pitches = [0.]
        turns = [0.]
        for i in range(len(data.sections())):
            row = data[f'position {i}']
            dt = row.getfloat('time_to_complete')
            pitch = row.getfloat('base_angle_pitch')
            yaw = row.getfloat('base_angle_yaw')
            if not (0 < dt <= 1 and -.263 <= pitch <= 0 and abs(yaw) <= .123
                    and row.getfloat('base_angle_roll') == 0
                    and all(row.getint('stance_'+leg)==1 for leg in ('fl','fr','bl','br'))):
                raise ValueError('Expected Pavlov all-stance head shake')
            self.times.append(self.times[-1]+dt)
            self.pitches.append(pitch)
            # The original ROS callback adds each delta to measured heading.
            # Use the integrated shape, scaled once for the entire chassis.
            turns.append(turns[-1]+yaw)
        if len(turns)!=102 or max(turns)<=0 or min(turns)>=0:
            raise ValueError('Incomplete Pavlov sequence')
        turns[-1] = 0.
        scale = max(map(abs,turns))
        self.turns = [v/scale for v in turns]
        self.elapsed = None
        self.pitch_ramp = self.pitch_smooth = 0.

    def play(self):
        if not self.posture_locked and self.elapsed is None and max(abs(self.yaw),abs(self.pitch),abs(self.target))<.005:
            self.elapsed = 0.

    def stop(self):
        self.elapsed = None
        super().stop()

    def advance(self,now,dt):
        # Manual input uses the existing paired-stick control and timeout.
        if self.elapsed is None:
            super().advance(now,dt)
            goal = 0.
        else:
            self.elapsed += dt
            i = bisect.bisect_right(self.times,self.elapsed)
            if i == len(self.times):
                self.stop()
                goal = 0.
            else:
                u = (self.elapsed-self.times[i-1])/(self.times[i]-self.times[i-1])
                def lerp(values):
                    return values[i-1]*(1-u)+values[i]*u
                self.target = self.LIMIT*lerp(self.turns)
                goal = lerp(self.pitches)
            # Smooth both axes before solving any of the twelve joints.
            delta = math.radians(35)*dt
            self.ramp += max(-delta,min(delta,self.target-self.ramp))
            a = 1-math.exp(-dt/.085)
            self.smooth += a*(self.ramp-self.smooth)
            self.yaw += a*(self.smooth-self.yaw)
        delta = math.radians(30)*dt
        self.pitch_ramp += max(-delta,min(delta,goal-self.pitch_ramp))
        a = 1-math.exp(-dt/.085)
        self.pitch_smooth += a*(self.pitch_ramp-self.pitch_smooth)
        self.pitch += a*(self.pitch_smooth-self.pitch)
        return self.yaw
