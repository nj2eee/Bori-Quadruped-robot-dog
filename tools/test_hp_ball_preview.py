"""Exercise the Mac preview worker with synthetic NV12 data, without a camera."""
import json
from pathlib import Path
import subprocess
import sys
import unittest

import cv2
import numpy as np


def frame(radius):
    image = np.zeros((480, 640, 3), np.uint8)
    if radius:
        cv2.circle(image, (320, 240), radius, (0, 225, 255), -1)
    yuv = cv2.cvtColor(image, cv2.COLOR_BGR2YUV_I420).ravel()
    end = 640 * 480
    return yuv[:end].tobytes() + yuv[end:].reshape(2, -1).T.tobytes()


class PreviewTest(unittest.TestCase):
    def test_preview(self):
        worker = Path(__file__).parent / 'hp_mac' / 'ball.py'
        data = b''.join(frame(r) for r in (0, 30, 30, 90)) + b'incomplete'
        output = subprocess.check_output([sys.executable, '-I', str(worker)],
                                         input=data, timeout=15)
        replies = [json.loads(line) for line in output.splitlines()]
        self.assertEqual([item['state'] for item in replies],
                         ['Checking', 'Acquiring', 'Approach', 'Close - stopped'])
        self.assertIsNone(replies[0]['circle'])
        np.testing.assert_allclose(replies[-1]['circle'], [320, 240, 90], atol=3)


if __name__ == '__main__':
    unittest.main()
