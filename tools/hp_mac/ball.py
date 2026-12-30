"""Preview only. Read NV12 frames and return the shared tracker's status and circle."""
import json
from pathlib import Path
import sys
import time

import cv2
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / 'pavlov_mini_pybullet/scripts'))
from ball_tracker import Tracker


def main():
    tracker = Tracker()
    previous = None
    size = 640 * 720
    while True:
        data = sys.stdin.buffer.read(size)
        if len(data) != size:
            return
        now = time.monotonic()
        if previous is not None and now - previous > .25:
            tracker = Tracker()
        previous = now
        frame = cv2.cvtColor(np.frombuffer(data, np.uint8).reshape(720, 640),
                             cv2.COLOR_YUV2BGR_NV12)
        state, _, _, ball = tracker.update(frame, now, time.monotonic())
        print(json.dumps(dict(state=state, circle=ball)), flush=True)


if __name__ == '__main__':
    main()
