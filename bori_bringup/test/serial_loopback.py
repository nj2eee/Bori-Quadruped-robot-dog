"""Linux PTY integration test. No real USB device is opened."""
import json
import os
import sys
import tempfile
import threading
import time
import tty
from pathlib import Path
from types import SimpleNamespace

sys.path.insert(0, str(Path(__file__).resolve().parents[1]/'scripts'))
import rclpy
from bridge import Bridge
from protocol import JOINTS
from sensor_msgs.msg import JointState


def test():
    master, slave = os.openpty()
    tty.setraw(slave)
    seen = []
    power = [b'']

    def device():
        with os.fdopen(master,'r+b',buffering=0) as io:
            for raw in io:
                line = raw.decode().strip()
                seen.append(line)
                fields = line.split(',')
                ack = 'PONG,1' if line == 'PING' else 'ACK,'+','.join(fields[:2])
                if fields[0] == 'SET':
                    io.write(power[0])
                    io.write(b'IMU,0,0,0,1,0,0,0,0,0,0\nCONTACT,1,0,0,1\n')
                io.write((ack+'\n').encode())

    threading.Thread(target=device, daemon=True).start()
    with tempfile.TemporaryDirectory() as tmp:
        path = Path(tmp)/'mock.json'
        path.write_text(json.dumps(dict(verified=True,joints=dict.fromkeys(JOINTS,[-1,1,1200,1800]))))
        rclpy.init(args=['--ros-args','-p','pack_limit_a:=10.0','-p','port:='+os.ttyname(slave),'-p','calibration:='+str(path)])
        b = Bridge()
        arm = lambda: b.enable(SimpleNamespace(connect=True), SimpleNamespace()).result
        assert not arm()
        assert len([x for x in seen if x.startswith('CAL,')]) == 12
        msg = JointState(name=list(JOINTS),position=[0.]*12)
        b.command(msg)
        assert not arm()
        power[0] = b'POWER,12,2\n'
        b.command(msg)
        assert arm()
        power[0] = b'POWER,12,11\n'
        b.command(msg)
        b.poll()
        assert not b.armed and seen[-1] == 'DISABLE'
        power[0] = b'POWER,12,2\n'
        b.command(msg)
        assert arm() and seen[-1] == 'ENABLE'
        time.sleep(.20)
        b.poll()
        assert not b.armed and seen[-1] == 'DISABLE'
        b.command(msg)
        assert arm()
        msg.position[0] = 1.5
        b.command(msg)
        assert not b.armed and seen[-1] == 'DISABLE'
        b.usb.close()
        b.destroy_node()
        rclpy.shutdown()
        print('PASS: calibration, telemetry, enable interlock, stale and invalid command shutdown')


if __name__ == '__main__':
    test()
