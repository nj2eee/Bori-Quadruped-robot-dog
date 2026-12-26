"""Monocular cues for a straight, parallel-edged test lane. No depth input."""
import json
import math
from pathlib import Path
import cv2
import numpy as np


def attitude(q):
    x, y, z, w = q
    if not .98 < sum(a*a for a in q) < 1.02:
        raise ValueError("Invalid orientation")
    return (math.atan2(2*(w*x+y*z), 1-2*(x*x+y*y)),
            math.asin(max(-1., min(1., 2*(w*y-x*z)))))


class View:
    def __init__(self, cfg):
        self.size = (cfg['width'], cfg['height'])
        w, h = self.size
        fx, fy, cx, cy = [float(cfg[k]) for k in ('fx','fy','cx','cy')]
        self.down = math.radians(cfg['down_deg'])
        self.K = np.array([[fx,0,cx], [0,fy,cy], [0,0,1.]])
        d = np.array(cfg['distortion'], dtype=float)
        if not (cfg.get('verified') is True and type(w) is int and type(h) is int
                and 320 <= w <= 1920 and 240 <= h <= 1080 and 0 < cx < w and 0 < cy < h
                and 0 < fx < 5*w and 0 < fy < 5*w and 0 <= self.down < math.pi/3
                and d.shape == (5,) and np.isfinite(d).all()):
            raise ValueError("Need measured pinhole calibration and aligned camera")
        self.maps = cv2.initUndistortRectifyMap(self.K,d,None,self.K,self.size,cv2.CV_16SC2)
        self.previous = None
        self.count = 0

    @classmethod
    def load(cls, path):
        return cls(json.loads(Path(path).read_text()))

    def analyze(self, image, roll, pitch):
        kind, grade = self.detect(image, roll, pitch)
        self.count = self.count+1 if kind == self.previous else 1
        self.previous = kind
        # Report hazards immediately. Require persistent evidence for motion.
        if kind not in ('stairs','unknown') and self.count < 3:
            return 'unknown', 0.
        return kind, grade

    def detect(self, image, roll, pitch):
        w, h = self.size
        unknown = ('unknown', 0.)
        if image is None or image.shape != (h,w,3) or not (abs(roll)<.35 and abs(pitch)<.35):
            return unknown
        gray = cv2.remap(cv2.cvtColor(image, cv2.COLOR_BGR2GRAY), *self.maps, cv2.INTER_LINEAR)
        # Rotate image rays to a gravity-aligned forward view. Camera is
        # centered, has zero mounting roll/yaw and points down by self.down.
        def tilt(a):
            c, s = math.cos(a), math.sin(a)
            return np.array([[1,0,0],[0,c,s],[0,-s,c]])
        c, s = math.cos(roll), math.sin(roll)
        rotation = tilt(pitch) @ np.array([[c,-s,0],[s,c,0],[0,0,1]]) @ tilt(self.down)
        lines = cv2.HoughLinesP(cv2.Canny(cv2.GaussianBlur(gray,(5,5),0),45,120),
                                1, np.pi/360, 35, minLineLength=.15*w, maxLineGap=.025*w)
        if lines is None:
            return unknown
        left, right, rows = [], [], []
        transform = rotation @ np.linalg.inv(self.K)
        for x,y,u,v in lines[:,0]:
            if max(y,v)<.25*h or min(x,u)<.015*w or max(x,u)>.985*w:
                continue
            rays = transform @ np.array([[x,u],[y,v],[1.,1.]])
            if min(rays[2]) < .35:
                continue
            (ax,bx),(ay,by) = rays[:2]/rays[2]
            if abs(by-ay) < .14*abs(bx-ax) and abs(u-x)>.27*w and min(ax,bx)<0<max(ax,bx):
                rows.append((ay+by)/2)
            elif abs(v-y)>.20*h and max(y,v)>.65*h and abs(bx-ax)>.04:
                # Parallel ground boundaries meet at the grade's vanishing point.
                slope = (by-ay)/(bx-ax)
                if max(ax,bx)<0 and slope<-.25:
                    left.append((slope,ay-slope*ax))
                if min(ax,bx)>0 and slope>.25:
                    right.append((slope,ay-slope*ax))
        distinct = []
        for row in sorted(rows):
            if not distinct or row-distinct[-1]>.035:
                distinct.append(row)
        if len(distinct)>=3:
            return 'stairs', 0.
        if distinct or not left or not right:
            return unknown
        grades = []
        for m,b in left:
            for n,d in right:
                x = (d-b)/(m-n)
                if abs(x)>.12:
                    return unknown
                grades.append(math.degrees(math.atan2(-(m*x+b),math.hypot(1,x))))
        grade = float(np.median(grades))
        if np.ptp(grades)>4 or abs(grade)>22:
            return unknown
        return ('uphill' if grade>3 else 'downhill' if grade< -3 else 'level'), grade


class SceneMotion:
    """Coarse lateral motion for eyes only. Ignore frame-wide light changes."""
    def __init__(self):
        self.last = None

    def observe(self, bgr):
        small = cv2.resize(bgr,(80,60),interpolation=cv2.INTER_AREA)
        gray = cv2.GaussianBlur(cv2.cvtColor(small,cv2.COLOR_BGR2GRAY),(5,5),0)
        prev, self.last = self.last, gray
        if prev is None:
            return None
        cols = np.nonzero(cv2.absdiff(gray,prev)>28)[1]
        if not 45 <= len(cols) <= 1200:
            return None
        x = cols.mean()
        return 'left' if x<32 else 'right' if x>48 else None
