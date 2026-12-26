"""Exercise the same SSD1306 page buffer used by both displays."""
import ctypes
from pathlib import Path
import subprocess
import tempfile
import unittest


class RunningEyes(unittest.TestCase):
    def test_mirrored_frames(self):
        src = Path(__file__).resolve().parents[2]/'firmware/bori_face/src/eyes.cpp'
        with tempfile.TemporaryDirectory() as tmp:
            lib = Path(tmp)/'eyes.so'
            subprocess.run(['c++','-std=c++11','-shared','-fPIC',str(src),'-o',str(lib)],
                           check=True)
            draw = ctypes.CDLL(str(lib)).draw_eye
            draw.restype = None
            left, right = (ctypes.c_uint8*1024)(), (ctypes.c_uint8*1024)()
            for ms in (0, 700, 2400, 4100, 4230, 7200):
                draw(left,b'run',0,ms)
                draw(right,b'run',1,ms)
                for start in range(0,1024,128):
                    self.assertEqual(left[start:start+128],right[start:start+128][::-1])
                if ms == 0:
                    # The original left eye has a circular cutout open at the lid.
                    def lit(x,y):
                        return bool(left[(y//8)*128+x] & (1<<(y%8)))
                    self.assertFalse(lit(56,20))
                    self.assertFalse(lit(56,22))
                    self.assertTrue(lit(56,29))
                    self.assertTrue(lit(48,22))
                    self.assertTrue(lit(64,25))
