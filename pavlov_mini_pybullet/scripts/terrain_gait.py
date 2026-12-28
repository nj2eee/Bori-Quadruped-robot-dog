"""Simulation terrain gait. Lengths in metres, angles in radians."""
import math
import pybullet as pb
from skills_sim import pose
from st3215_hs import clip


class TerrainGait:
    def __init__(self, motors, period=.24, stride=.055, clearance=.035, gain=.85, depth=.14, shift=.04, cross=.05, heading=.11):
        self.m = motors
        self.shift,self.cross,self.heading = shift,cross,heading
        self.period, self.stride, self.clearance = period,stride,clearance
        self.gain,self.depth = gain,depth
        self.reset()

    def reset(self):
        self.phase = self.vx = self.vy = self.turn = self.lift = 0.
        self.heights = [0.]*4
        self.command = None
        self.grade = self.bank = 0.

    def step(self, vx, vy=0., turn=0.):
        # Evaluate at 50 Hz terrain planner ticks, including the first sample after reset.
        k = self.m.tick
        if self.command is not None and k*50//240 == (k-1)*50//240:
            return self.command
        self.vx += .16*(clip(vx/.16,1.)-self.vx)
        self.vy += .16*(clip(vy/.07,1.)-self.vy)
        self.turn += .16*(clip(turn/.65,1.)-self.turn)
        self.lift += .18*(min(1.,4*(abs(self.vx)+abs(self.vy)+abs(self.turn)))-self.lift)
        # Start on the same diagonal regardless of time spent at rest.
        if self.lift < .001:
            self.phase = 1/3
        else:
            self.phase = (self.phase+.02/self.period)%1.
        pos,q = pb.getBasePositionAndOrientation(self.m.body)
        yaw = pb.getEulerFromQuaternion(q)[2]
        co,si = math.cos(yaw),math.sin(yaw)
        plan,points = [],[]
        for leg,indices in self.m.joints.items():
            front = 1 if leg[0]=='f' else -1
            side = 1 if leg[1]=='l' else -1
            t = (self.phase+(.5 if front!=side else 0.))%1.
            stance = .58
            s = max(0.,(t-stance)/(1-stance))
            along = .5-t/stance if t<stance else -.5*math.cos(math.pi*s)
            x = along*(self.stride*self.vx-side*.026*self.turn)
            y = along*(.035*self.vy+front*.026*self.turn)
            x -= self.shift*self.grade
            y += along*(self.cross*self.bank*self.lift-front*self.heading*self.m.steer*self.lift)
            lift = self.clearance*self.lift*math.sin(math.pi*s)**2
            plan.append((indices,x,y,lift))
            a,b = front*.0917+x, side*.092+y
            points.append((pos[0]+co*a-si*b,pos[1]+si*a+co*b))
        rays = pb.rayTestBatch([(x,y,pos[2]+.08) for x,y in points],
                               [(x,y,pos[2]-.32) for x,y in points],collisionFilterMask=2)
        heights = [r[3][2] if r[0]>=0 else pos[2]-.16 for r in rays]
        fl,fr,bl,br = heights
        self.grade += .16*(clip((fl+fr-bl-br)/.367,.24)-self.grade)
        self.bank += .16*(clip((fl+bl-fr-br)/.368,.18)-self.bank)
        mean = sum(heights)/4
        out = [0.]*12
        for i,(indices,x,y,lift) in enumerate(plan):
            self.heights[i] += .4*(clip((heights[i]-mean)*(1.-(1.-self.gain)*self.lift),.029)-self.heights[i])
            d = max(.087,min(.177,self.depth-self.heights[i]-lift))
            for index,a in zip(indices,pose(x,d,math.atan2(y,d))):
                out[index] = a
        self.command = out
        return out
