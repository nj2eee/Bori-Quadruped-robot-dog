"""Read grayscale frames from the native preview. Return line coordinates only."""
import sys
import json
import cv2
import numpy as np

cv2.setNumThreads(1)


def edges(gray):
    # Same edge cues as terrain_view, in image space only. No assumed IMU.
    h,w = gray.shape
    lines = cv2.HoughLinesP(cv2.Canny(cv2.GaussianBlur(gray,(5,5),0),45,120),
                            1,np.pi/360,35,minLineLength=.15*w,maxLineGap=.025*w)
    rows, sides = [], [[],[]]
    if lines is None:
        return [],[]
    for x,y,u,v in lines.reshape(-1,4).tolist():
        if max(y,v)<.25*h or u==x:
            continue
        m=(v-y)/(u-x)
        if abs(m)<.14 and abs(u-x)>.27*w and min(x,u)<w/2<max(x,u):
            rows.append((y+m*(w/2-x),[x,y,u,v]))
        elif abs(v-y)>.2*h and max(y,v)>.65*h and .25<abs(m)<6:
            if max(x,u)<w/2 and m<0:
                sides[0].append([x,y,u,v])
            elif min(x,u)>w/2 and m>0:
                sides[1].append([x,y,u,v])
    chosen=[]
    for pos,line in sorted(rows,key=lambda r:-abs(r[1][2]-r[1][0])):
        if all(abs(pos-p)>.038*h for p,_ in chosen):
            chosen.append((pos,line))
    borders=[max(group,key=lambda l:abs(l[3]-l[1])) for group in sides if group]
    return [line for _,line in chosen], borders


if __name__=='__main__':
    while True:
        frame=sys.stdin.buffer.read(640*480)
        if len(frame)!=640*480:
            break
        print(json.dumps(edges(np.frombuffer(frame,np.uint8).reshape(480,640))),flush=True)
