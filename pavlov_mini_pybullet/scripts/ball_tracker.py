"""Image-only ball pursuit shared by the simulated and USB camera paths."""
import math
import cv2
import numpy as np


def detect(frame):
    """Largest sufficiently round yellow region, allowing dark printed markings."""
    hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
    mask = cv2.inRange(hsv, (18, 95, 75), (39, 255, 255))
    mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, np.ones((3, 3), np.uint8))
    best, area = None, 0
    for contour in cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)[0]:
        size = cv2.contourArea(contour)
        if size < max(22, area):
            continue
        (x, y), radius = cv2.minEnclosingCircle(contour)
        perimeter = cv2.arcLength(contour, True)
        if (size < .64*math.pi*radius**2 or 4*math.pi*size < .60*perimeter**2):
            continue
        best, area = (x, y, radius), size
    return best


class Tracker:
    def __init__(self, stop_fraction=.18):
        if not .05 <= stop_fraction <= .65:
            raise ValueError("Stop diameter must be 5–65% of image width")
        self.stop = stop_fraction
        self.close = False
        self.count = 0
        self.lost = None
        self.direction = 1
        self.last = None

    def update(self, frame, stamp, now):
        # A working camera seeing empty floor is different from a stale feed.
        if (frame is None or not 0 <= now-stamp <= .25 or
                (self.last is not None and stamp <= self.last)):
            self.count = 0
            return 'Camera fault', 0., 0., None
        self.last = stamp
        ball = detect(frame)
        if ball is None:
            self.count = 0
            if self.lost is None:
                self.lost = now
            if now-self.lost < .35:
                return 'Checking', 0., 0., None
            return 'Search', 0., .52*self.direction, None
        self.lost = None
        x, _, radius = ball
        error = 1-2*x/frame.shape[1]
        size = 2*radius/frame.shape[1]
        if abs(error) > .09:
            self.direction = 1 if error > 0 else -1
        self.count += 1
        self.close = size >= self.stop*(.82 if self.close else 1.)
        if self.close:
            return 'Close - stopped', 0., 0., ball
        if self.count < 2:
            return 'Acquiring', 0., 0., ball
        turn = math.copysign(min(.54, max(.16, abs(error)*1.1)), error) if abs(error) > .075 else 0.
        if abs(error) > .26 or x-radius <= 1 or x+radius >= frame.shape[1]-2:
            return 'Align', 0., turn, ball
        speed = min(.14, max(.045, (.99-size/self.stop)*.24))
        return 'Approach', speed, turn, ball


def overlay(frame, result):
    state, speed, turn, ball = result
    view = cv2.resize(frame, (400, 300))
    if ball:
        x, y, r = ball
        scale = 400/frame.shape[1]
        cv2.circle(view, (round(x*scale), round(y*300/frame.shape[0])),
                   round(r*scale)+4, (50,240,100), 2)
    cv2.rectangle(view,(0,0),(400,32),(32,23,16),-1)
    cv2.putText(view, state.upper(), (8,22), cv2.FONT_HERSHEY_SIMPLEX,.54,(60,210,255),1,cv2.LINE_AA)
    cv2.putText(view, f'{speed:.2f} m/s  {turn:+.2f} rad/s', (196,21),
                cv2.FONT_HERSHEY_SIMPLEX,.43,(240,245,245),1,cv2.LINE_AA)
    return view
