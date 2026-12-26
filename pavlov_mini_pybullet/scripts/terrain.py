"""Parallel test lanes in metres. Only the decks and landing pads collide."""
import math
import pybullet as pb

NAMES = ('5 deg ramp', '12 deg ramp', '8 mm stairs', '20 mm stairs', '8 deg bank')
COLORS = ((.08,.85,.73),(.13,.63,1.),(1.,.76,.18),(1.,.37,.15),(.72,.52,1.))
HALF_WIDTH = .52
BASE = .11
PITCH = 1.28
TOP = (1.2*math.tan(math.radians(5)),1.2*math.tan(math.radians(12)),.048,.12,0.)
CENTER = (2.05,-2*PITCH,.14)


def checkpoint(number):
    lane = (number-1)%5
    x = 0. if number<=5 else (4.1 if number==10 else 2.05)
    y = -PITCH*lane
    z = BASE + (TOP[lane] if number>5 else 0.)
    roll = math.radians(8) if lane==4 else 0.
    if lane==4:
        y -= .17*math.sin(roll)
        z += .17*(math.cos(roll)-1)
    q = pb.getQuaternionFromEuler([roll,0,0])
    if number==10:
        q = pb.multiplyTransforms([0]*3,q,[0]*3,[0,0,1,0])[1]
    return [x,y,z+.17],q


def course_view(pos, yaw):
    """Synthetic face input only. Sample the course layout ahead of the nose."""
    for distance in (.15,.30,.45,.60):
        x = pos[0] + distance*math.cos(yaw)
        y = pos[1] + distance*math.sin(yaw)
        lane = round(-y/PITCH)
        if not 0 <= lane < 5 or abs(y+lane*PITCH)>HALF_WIDTH:
            continue
        if lane == 4 and -.6 <= x <= 4.7:
            return 'bank'
        if lane in (2,3):
            if .45 <= x <= 1.45 or 2.65 <= x <= 3.65:
                return 'stairs'
        elif .45 <= x <= 1.65 or 2.45 <= x <= 3.65:
            return 'uphill' if (x < 2) == (math.cos(yaw)>0) else 'downhill'
    return 'level'


class Course:
    def __init__(self):
        self.surfaces = set()
        self.markings = []
        self.box(CENTER[:2]+(-.008,), (15,15,.01), (.07,.11,.17))
        for lane,color in enumerate(COLORS):
            self.lane = lane
            self.color = color
            self.y = -PITCH*lane
            self.roll = math.radians(8) if lane==4 else 0.
            if lane==4:
                self.deck(-.6,4.7,0,0)
            else:
                self.deck(-.6,.45,0,0)
                self.deck(3.65,4.7,0,0)
                h = TOP[lane]
                if lane<2:
                    self.deck(.45,1.65,0,h)
                    self.deck(1.65,2.45,h,h)
                    self.deck(2.45,3.65,h,0)
                else:
                    for i in range(5):
                        a = .45+i*.2
                        z = (i+1)*h/6
                        self.deck(a,a+.2,z,z,True)
                        self.deck(3.9-a,4.1-a,z,z,True)
                    self.deck(1.45,2.65,h,h,True)
            for x in (.28,3.82):
                self.paint(x,0,.002,(.025,.97,.002),color)
            for side in (-1,1):
                for j in range(4):
                    self.paint(4.15+j*.07,side*.32,.002,(.034,.20,.002),color)
            self.digit(lane+1)
        # Batch painted lines to avoid creating hundreds of physics bodies.
        for i in range(0,len(self.markings),12):
            batch = self.markings[i:i+12]
            v = pb.createVisualShapeArray(shapeTypes=[pb.GEOM_BOX]*len(batch),
                halfExtents=[m[0] for m in batch], rgbaColors=[m[1] for m in batch],
                visualFramePositions=[m[2] for m in batch], visualFrameOrientations=[m[3] for m in batch])
            pb.createMultiBody(0,-1,v)

    def box(self, center, size, color, quat=(0,0,0,1), solid=False):
        half = [d/2 for d in size]
        if not solid:
            self.markings.append((half,(*color,1),center,quat))
            return
        c = pb.createCollisionShape(pb.GEOM_BOX,halfExtents=half)
        v = pb.createVisualShape(pb.GEOM_BOX,halfExtents=half,rgbaColor=(*color,1))
        body = pb.createMultiBody(0,c,v,center,quat)
        pb.changeDynamics(body,-1,lateralFriction=1.,spinningFriction=.01,rollingFriction=.01)
        self.surfaces.add(body)

    def paint(self,x,y,z,size,color):
        self.box((x,self.y+y*math.cos(self.roll),BASE+z+y*math.sin(self.roll)),
                 size,color,pb.getQuaternionFromEuler([self.roll,0,0]))

    def deck(self,a,b,start,end,stair=False):
        pitch = -math.atan2(end-start,b-a)
        q = pb.getQuaternionFromEuler([self.roll,pitch,0])
        origin = [(a+b)/2,self.y,BASE+(start+end)/2]
        length = math.hypot(b-a,end-start)
        def local(x,y,z):
            return pb.multiplyTransforms(origin,q,[x,y,z],[0,0,0,1])[0]
        # Align the top face exactly with both endpoints. The underside of
        # rising decks is buried below the adjacent lower landing.
        depth = .10 if self.roll else BASE+min(start,end)
        self.box(local(0,0,-depth/2),(length,2*HALF_WIDTH,depth),(.39,.48,.58),q,True)
        for side in (-1,1):
            self.box(local(0,side*.487,.001),(length,.037,.002),self.color,q)
        if stair:
            for side in (-1,1):
                self.box(local(side*(length/2-.007),0,.001),(.013,.93,.002),self.color,q)
        elif pitch or self.roll:
            for i in range(round(length/.25)):
                for side in (-1,1):
                    self.box(local(-length/2+.12+i*.25,side*.427,.001),
                             (.014,.062,.002),(.95,.98,1),q)

    def digit(self,n):
        # Seven-segment lane numbers on the starting pads, readable facing +X.
        segments = [(1,0),( .5,-1),(-.5,-1),(-1,0),(-.5,1),(.5,1),(0,0)]
        for i in ('12','01643','01623','5612','05623')[n-1]:
            x,y = segments[int(i)]
            size = (.026,.164,.002) if y==0 else (.16,.026,.002)
            self.paint(-.343+x*.16,y*.08,.002,size,self.color)


class TiltBoard:
    """A movable support for repeatable stationary balance tests."""
    center = (0.,1.65,.32)
    duration = 14.

    def __init__(self):
        half = [.68,.56,.025]
        shape = pb.createCollisionShape(pb.GEOM_BOX,halfExtents=half)
        visual = pb.createVisualShape(pb.GEOM_BOX,halfExtents=half,rgbaColor=[.86,.58,.28,1])
        self.body = pb.createMultiBody(0,shape,visual,self.center)
        pb.changeDynamics(self.body,-1,lateralFriction=1.,spinningFriction=.01,rollingFriction=.01)
        self.move(0)

    def move(self,t):
        # Smooth rise, hold and release. Pitch first and then roll.
        def wave(t):
            f = min(1.,max(0.,min(t,5.-t)/2.))
            return (1-math.cos(math.pi*f))*.5
        r,p = math.radians(12)*wave(t-7.),math.radians(15)*wave(t-1.)
        q = pb.getQuaternionFromEuler((r,p,0))
        origin = pb.multiplyTransforms(self.center,q,[0,0,-.025],[0,0,0,1])[0]
        pb.resetBasePositionAndOrientation(self.body,origin,q)
        return r,p
