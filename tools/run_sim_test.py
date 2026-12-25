"""Own just the test launch process group, including on timeout."""
import os
import signal
import subprocess
import sys
import time

launch = subprocess.Popen(['ros2', 'launch', 'bori_bringup', 'bori.launch.py',
                           'mode:=sim', 'python:='+sys.argv[1]], start_new_session=True)
try:
    time.sleep(3)
    if launch.poll() is not None:
        raise RuntimeError('Simulator launch exited early')
    if sys.argv[2:] == ['tricks']:
        subprocess.run([sys.executable, 'tools/check_tricks.py'], timeout=70, check=True)
    else:
        subprocess.run(['ros2', 'run', 'bori_bringup', 'check_walk.py'], timeout=40, check=True)
finally:
    if launch.poll() is None:
        launch.send_signal(signal.SIGINT)
        try:
            launch.wait(timeout=10)
        except subprocess.TimeoutExpired:
            os.killpg(launch.pid, signal.SIGKILL)
            launch.wait()
            raise
