"""Synthetic HP camera inputs and PyBullet course positions, no hardware."""
import sys
from pathlib import Path

import numpy as np
root = Path(__file__).resolve().parents[1]
sys.path.insert(0,str(root/'bori_bringup/scripts'))
from terrain_view import SceneMotion


def check_scene():
    frame = np.zeros((240,320,3),np.uint8)
    for direction,x in [('left',30),('right',250)]:
        motion = SceneMotion()
        assert motion.observe(frame) is None
        moved = frame.copy()
        moved[50:120,x:x+40] = 180
        assert motion.observe(moved) == direction
        assert motion.observe(moved) is None
        assert motion.observe(np.full_like(frame,255)) is None
    print('PASS: scene motion left/right, static frames and lighting changes')


if __name__ == '__main__':
    check_scene()
