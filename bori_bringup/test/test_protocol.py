import sys
import unittest
from pathlib import Path
import json
import tempfile

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'scripts'))
import protocol as p


class ProtocolTests(unittest.TestCase):
    def test_reorder(self):
        self.assertEqual(p.ordered(p.JOINTS[::-1], range(12)), list(range(11,-1,-1)))
        for names in [p.JOINTS[:10], ['hip1_fl']*12]:
            self.assertRaises(ValueError, p.ordered, names, [0]*12)

    def test_limits(self):
        limits = [[-1,1,2000,1000]]*12
        self.assertEqual(p.calibrate(0, limits[0]), 'STCAL,0,-1,1,2000,1000')
        self.assertEqual(len(p.target(1,[0]*12,limits).split(',')), 14)
        for v in [float('nan'),float('inf'),1.001,-1.001]:
            self.assertRaises(ValueError, p.target, 1, [v]*12, limits)

    def test_encoder(self):
        limits = [[-1, 1, 3000, 1000]]*12
        self.assertEqual(p.feedback('ST,12,2000,118,35,20', limits), (11,0.,11.8,35,20))
        for line in ('ST,0,12,120,30,4','ST,13,12,120,30,4','ST,1,4096,120,30,4'):
            self.assertRaises(ValueError,p.feedback,line,limits)
        with tempfile.TemporaryDirectory() as d:
            path = Path(d)/'old.json'
            path.write_text(json.dumps(dict(verified=True,joints=dict.fromkeys(p.JOINTS,[-1,1,1200,1800]))))
            self.assertRaises(ValueError,p.load_calibration,path)

    def test_sensors(self):
        self.assertEqual(p.decode('CONTACT,0,1,0,1')[1],[False,True,False,True])
        for line in ['CONTACT,1,0', 'CONTACT,0,1,2,0','IMU,0,0,0,0,0,0,0,0,0,0',
                     'IMU,0,0,0,1,0,0,0,nan,0,0']:
            self.assertRaises(ValueError,p.decode,line)

    def test_calibration(self):
        self.assertRaises(ValueError, p.load_calibration, ROOT/'config/calibration.example.json')
        with tempfile.TemporaryDirectory() as d:
            path = Path(d)/'test.json'
            for row in [[0,1,-1,1500],[0,1,1000,4096],[0,1,0,3000],[0,1,100.5,500],[1,0,1000,2000],[0,1,1000,1000]]:
                path.write_text(json.dumps(dict(model="ST3215-HS",verified=True,joints=dict.fromkeys(p.JOINTS,row))))
                self.assertRaises(ValueError,p.load_calibration,path)


if __name__ == '__main__':
    unittest.main()
