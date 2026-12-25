"""Calibrate a fixed HP webcam with a planar 9 by 6 inner-corner checkerboard."""
import argparse
import json
import math
from pathlib import Path

import cv2
import numpy as np

PATTERN = (9,6)
GRID = np.zeros((54,3),np.float32)
GRID[:,:2] = np.mgrid[:9,:6].T.reshape(-1,2)


def solve(views, vertical, size):
    if len(views)<15:
        raise ValueError("Capture at least 15 varied poses")
    error,K,d,_,_ = cv2.calibrateCamera([GRID]*len(views),views,size,None,None)
    if not error < 1.0:
        raise ValueError(f"Reprojection RMS {error:.2f} px. Retry with sharper, varied views")
    ok,r,_ = cv2.solvePnP(GRID,vertical,K,d)
    if not ok:
        raise ValueError("Invalid vertical reference")
    # The short axis of the checkerboard points along gravity in this view.
    v = cv2.Rodrigues(r)[0][:,1]
    if v[1]<0:
        v = -v
    if abs(v[0])>.035:
        raise ValueError("Level the body, camera roll and reference board")
    down = math.degrees(math.atan2(v[2],v[1]))
    if not 0 <= down < 60:
        raise ValueError("Check vertical reference and point camera slightly downward")
    return dict(verified=False,width=size[0],height=size[1],fx=float(K[0,0]),fy=float(K[1,1]),
                cx=float(K[0,2]),cy=float(K[1,2]),distortion=d.ravel().tolist(),
                down_deg=down,rms_px=error)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--camera',default='/dev/video0')
    parser.add_argument('--small',action='store_true',help='Request 320x240 instead of 640x480')
    parser.add_argument('--output',default='hp.local.json')
    args = parser.parse_args()
    cam = cv2.VideoCapture(args.camera,cv2.CAP_V4L2)
    cam.set(cv2.CAP_PROP_FRAME_WIDTH,320 if args.small else 640)
    cam.set(cv2.CAP_PROP_FRAME_HEIGHT,240 if args.small else 480)
    views = []
    try:
        while True:
            ok,frame = cam.read()
            if not ok:
                raise RuntimeError("No frame from "+args.camera)
            gray = cv2.cvtColor(frame,cv2.COLOR_BGR2GRAY)
            found,points = cv2.findChessboardCorners(gray,PATTERN,cv2.CALIB_CB_FAST_CHECK)
            if found:
                cv2.cornerSubPix(gray,points,(5,5),(-1,-1),
                                 (cv2.TERM_CRITERIA_EPS|cv2.TERM_CRITERIA_COUNT,30,.001))
                cv2.drawChessboardCorners(frame,PATTERN,points,True)
            cv2.putText(frame,f'{len(views)} views | Space capture | V vertical | Esc exit',
                        (10,24),cv2.FONT_HERSHEY_SIMPLEX,.52,(0,255,255),1)
            cv2.imshow('HP Webcam 1300',frame)
            key = cv2.waitKey(15)&255
            if key==27:
                return
            if found and key==32:
                views.append(points.copy())
            if found and key==ord('v') and len(views)>=15:
                cfg = solve(views,points,gray.shape[::-1])
                with Path(args.output).open('x') as out:
                    json.dump(cfg,out,indent=2)
                print(cfg)
                return
    finally:
        cam.release()
        cv2.destroyAllWindows()


if __name__ == '__main__':
    main()
