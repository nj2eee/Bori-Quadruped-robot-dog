"""Exercise the HTTP endpoint with stand-ins for the ROS and Bullet APIs."""
import json
import os
import sys
import time
import unittest
import urllib.request
from types import SimpleNamespace as NS
from unittest.mock import MagicMock, patch

with patch.dict(sys.modules,{m:MagicMock() for m in
        ['pybullet','std_msgs.msg','std_srvs.srv','geometry_msgs.msg','pavlov_mini_msgs.srv','pavlov_mini_msgs.msg']}):
    import mobile_pilot as api


class TestPilot(unittest.TestCase):
    def setUp(self):
        self.node=n=MagicMock()
        n.twist=n.course=n.look=False
        n.action=n.notice=''
        n.tick=500
        n.driving=False
        n.ball.active=False
        n.contact_msg.feet_stance=[True]*4
        n.joint_state=NS(position=[0.]*12,name=['leg']*12)
        n.station=0
        n.trick.return_value=NS(info='dance',result=True)
        api.pb.getEulerFromQuaternion.return_value=(0,0,0)
        api.pb.getBaseVelocity.return_value=((.1,0,0),())
        with patch.dict(os.environ,BORI_BIND='127.0.0.1',BORI_PORT='0'),patch.object(api.secrets,'token_urlsafe',return_value='secret'):
            self.p=api.MobilePilot(n)
        self.addCleanup(self.p.server.server_close)
        self.addCleanup(self.p.server.shutdown)

    def post(self,seq,action='',enabled=True,client='phone',token='secret',axes=(0,0,0)):
        body=json.dumps(dict(seq=seq,action=action,enabled=enabled,client=client,axes=axes,speed='Run')).encode()
        req=urllib.request.Request(f'http://127.0.0.1:{self.p.server.server_port}/pilot',body,{'X-Bori':token})
        with urllib.request.urlopen(req,timeout=2) as res:
            return json.load(res)

    def tick(self):
        self.p.update((0,0,0),(0,0,0,1))

    def test_stop_between_ticks(self):
        self.post(1,axes=(1,0,0))
        self.tick()
        self.node.spoken = (float("inf"), "walk")
        self.post(2,enabled=False)
        self.post(3)
        self.tick()
        self.node.gait.call_async.assert_called_once()
        self.assertIsNone(self.node.spoken)
        self.assertFalse(self.p.active)

    def test_drive_status(self):
        self.post(1,axes=(1,0,0))
        self.node.driving=True
        self.tick()
        self.assertEqual(self.p.state["action"],"driving")
        self.node.action="sit"
        self.tick()
        self.assertEqual(self.p.state["action"],"crawl")

    def test_takeover_after_timeout(self):
        self.post(1,action='walk')
        self.tick()
        self.node.spoken = (float("inf"), "walk")
        with patch.object(api.time,'monotonic',return_value=time.monotonic()+.7):
            self.post(1,client='other')
            self.tick()
        self.assertIsNone(self.node.spoken)
        self.assertFalse(self.p.active)

    def test_look_manual_cancel(self):
        self.node.look = True
        self.node.twist = MagicMock(elapsed=.8)
        self.post(1,axes=(0,1,-1))
        self.tick()
        self.node.twist.stop.assert_called_once()

    def test_session(self):
        self.tick()
        self.assertEqual(self.post(1,'dance')['speed'],10)
        self.post(2)
        self.tick()
        self.tick()
        self.node.trick.assert_called_once()
        for args,code in [({'client':'other'},409),({'token':'bad'},403),({'axes':[2,0,0]},400)]:
            with self.assertRaises(urllib.error.HTTPError) as caught:
                self.post(3,**args)
            self.assertEqual(caught.exception.code,code)
            caught.exception.close()
        self.post(4,axes=(1,0,0))
        self.tick()
        self.assertEqual(self.p.axes,(1,0,0))
        with patch.object(api.time,'monotonic',return_value=time.monotonic()+.4):
            self.tick()
        self.assertFalse(self.p.active)
        self.node.set_tracking.assert_called_with(False)
        self.node.gait.call_async.assert_called_once()
        self.post(5,'jump',enabled=False)
        self.tick()
        self.node.trick.assert_called_once()

if __name__=='__main__':
    unittest.main()
