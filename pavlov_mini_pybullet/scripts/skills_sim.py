"""Timed joint-space tricks for the PyBullet robot only."""
import math


class PawWake:
    """Recognize one front contact opening and closing at 240 physics ticks/s."""
    def __init__(self):
        self.reset()

    def reset(self):
        self.grounded = self.lifted = self.paw = self.returned = None

    def update(self, tick, feet, seated):
        if not seated or len(feet) != 4 or not all(feet[2:]) or not any(feet[:2]):
            self.reset()
            return False
        if all(feet):
            if self.grounded is None:
                self.grounded = tick
            if self.lifted is not None:
                if self.returned is None:
                    self.returned = tick
                if tick-self.returned >= 24:  # 100 ms back on all four
                    wake = self.returned-self.lifted >= 48  # plus 50 ms contact filter
                    self.reset()
                    return wake
        elif self.grounded is None or tick-self.grounded < 120:
            self.reset()
        elif self.lifted is None:
            self.lifted, self.paw = tick, 0 if not feet[0] else 1
        elif self.returned is not None or feet[self.paw]:
            self.reset()
        return False


def blend(t, start, end):
    u = min(1., max(0., (t-start)/(end-start)))
    return u*u*(3-2*u)


def pose(x, depth, roll=0.):
    # Equal ~100 mm links in the sagittal plane.
    knee = -2*math.acos(math.hypot(x,depth)/.2)
    hip = -math.atan2(x,depth)-knee/2
    return roll, hip, knee


def mix(a,b,u):
    return tuple(x+(y-x)*u for x,y in zip(a,b))


DURATION = {'shake': 4., 'beg': 5., 'jump': 2., 'dance': 6., 'lookup': 3.}


SIT_TIME = 1.0


def targets(joints, name, t):
    neutral = pose(0,.15)
    out = [0.]*12
    for leg,ids in joints.items():
        if name in ('sit','stand'):
            u = blend(t,0.,SIT_TIME)
            depth = .15-.05*(u if name == 'sit' else 1-u)
            # Transfer load between diagonals during the transition only.
            # The endpoints are still the same symmetric four-foot poses.
            first = (leg in ('fl','br')) == (name == 'sit')
            phase = 2*t/SIT_TIME - (0 if first else 1)
            if 0 < phase < 1:
                depth -= .006*math.sin(math.pi*phase)**2
            stride = .0135*(1.14 if leg[1]=='l' else .86)
            angles = pose(stride*(blend(phase,0.,1.)-u),depth)
        elif name == 'lookup':
            lift = blend(t,0.,.8) - blend(t,2.2,3.)
            angles = pose(0,.15 + (.015 if leg[0]=='f' else -.015)*lift)
        elif name == 'shake':
            shift = blend(t,.2,.85)-blend(t,3.1,3.8)
            paw = blend(t,.9,1.4)-blend(t,2.65,3.1)
            angles = mix(neutral,pose(.033,.145,.16),shift)
            if leg == 'fl':
                angles = mix(angles,pose(.088,.063+.018*math.cos(10*t),.12),paw)
        elif name == 'beg':
            sit = blend(t,.2,1.2)
            paws = blend(t,1.25,1.85)
            if leg[0]=='f':
                angles = mix(neutral,pose(.012,.188),sit)
                angles = mix(angles,pose(.078,.067+.012*math.cos(9*t)),paws)
                if t >= 3.:
                    angles = mix(pose(.078,.067),neutral,blend(t,3.4,4.3))
            else:
                angles = mix(neutral,(0.,0.,-1.02),sit)
                angles = mix(angles,(0.,0.,-2.28),blend(t,3.,3.5))
                angles = mix(angles,neutral,blend(t,3.8,4.8))
        elif name == 'dance':
            # Four side-to-side swings, two dips per swing and a nod on each beat.
            fade = blend(t,0.,.6) - blend(t,5.4,6.)
            phase = math.tau * t / 1.5
            front = 1 if leg[0] == 'f' else -1
            dip = .010 * (1 - math.cos(2*phase))
            nod = .009 * front * math.sin(2*phase)
            angles = pose(0, .15 + fade*(nod-dip), .13*fade*math.sin(phase))
        elif name == 'jump':
            # Give the slower standard servo time to extend before the tuck.
            depth = (.15-.047*blend(t,.18,.66)+.067*blend(t,.7,.86)
                     -.035*blend(t,.99,1.065)+.015*blend(t,1.15,1.65))
            angles = pose(0,depth)
        else:
            raise ValueError(name)
        for i,angle in zip(ids,angles):
            out[i] = angle
    return out
