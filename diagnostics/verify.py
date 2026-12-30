"""Run in an unused, localhost-only domain. Commands go to /bori_sim only."""
import json
import os
from pathlib import Path
import signal
import subprocess as sp
import sys
import tempfile
import time
from urllib.request import urlopen

from ament_index_python.packages import get_package_share_directory, get_package_prefix

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent
NS = 'robot_name:=bori_sim'
PORT = os.environ.get('BORI_TEST_PORT', '18787')


def state():
    with urlopen(f'http://127.0.0.1:{PORT}/api/state', timeout=2) as response:
        return json.load(response)


def wait_for(predicate, timeout=10):
    deadline = time.monotonic()+timeout
    while time.monotonic() < deadline:
        try:
            s = state()
            if predicate(s.get('data') or {}):
                return s
        except OSError:
            pass
        time.sleep(.1)
    raise RuntimeError('Missing expected telemetry')


def stop(child):
    if child.poll() is None:
        os.killpg(child.pid, signal.SIGINT)
        try:
            child.wait(timeout=5)
        except sp.TimeoutExpired:
            os.killpg(child.pid, signal.SIGTERM)
            child.wait(timeout=5)


def check(folder):
    env = dict(os.environ, ROS_DOMAIN_ID=os.environ.get('BORI_TEST_DOMAIN','93'),
               ROS_AUTOMATIC_DISCOVERY_RANGE='LOCALHOST', BORI_PORT=PORT,
               BORI_LOG_DIR=folder, BORI_PYTHON=sys.executable, BORI_KEYS='0')
    urdf = Path(get_package_share_directory('pavlov_mini_description'))/'urdf/pavlov_mini.urdf'
    controller = os.environ.get('BORI_CONTROLLER') or str(
        Path(get_package_prefix('gait_control_ros2'))/'lib/gait_control_ros2/bori_controller')
    children = []

    def spawn(*args):
        proc = sp.Popen(args, env=env, start_new_session=True)
        children.append(proc)
        return proc

    try:
        spawn(controller, '--ros-args', '-p', NS, '-p', f'urdf_path:={urdf}')
        sim = spawn(sys.executable, ROOT/'pavlov_mini_pybullet/scripts/pavlov_mini_pybullet_node.py',
                    '--ros-args', '-p', NS)
        monitor = spawn(HERE/'run.sh', '--camera-topic', 'test_image')
        wait_for(lambda d: d.get('guard') == 'idle' and len(d.get('command_deg', [])) == 12, 30)
        assert all(p.poll() is None for p in children)
        # Test the optional image observer using a synthetic target, no webcam.
        sp.run([sys.executable, HERE/'test_image.py'], env=env, timeout=15, check=True)
        wait_for(lambda d: 'camera' not in d)
        sp.run([sys.executable, ROOT/'bori_bringup/scripts/check_walk.py','--run'],
               env=env, timeout=60, check=True)
        stop(sim)
        assert sim.returncode == 0, "Simulator shutdown failed"
        wait_for(lambda d: 'imu missing' in d.get('alerts', []) and d.get('guard') == 'imu_stop')
        stop(monitor)
        rows = [json.loads(line) for line in (Path(folder)/'flight.ndjson').read_text().splitlines()]
        assert all('camera' not in r for r in rows)
        assert any(r.get('ball') is True for r in rows)
        moving = [r for r in rows if r.get('mode') == 'Run' and r.get('speed',0) > .25]
        assert moving and any(len(r.get('torque_nm', [])) == 12 and len(r.get('feet', [])) == 4
                              and len(r.get('imu', [])) == 3 for r in moving)
        assert any('imu missing' in r['alerts'] for r in rows)
        print(f'PASS: {len(rows)} records, {len(moving)} running samples, camera redaction, sensor loss')
    finally:
        for child in reversed(children):
            stop(child)


if __name__ == '__main__':
    with tempfile.TemporaryDirectory() as folder:
        check(folder)
