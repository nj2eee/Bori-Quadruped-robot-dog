"""Run on an isolated PyBullet domain with face_preview:=true. Never addresses /bori."""
import sys
import time
import rclpy
from std_msgs.msg import String
from pavlov_mini_msgs.srv import SetGait

rclpy.init()
node = rclpy.create_node('check_face',namespace='/bori_sim')
service = node.create_client(SetGait,'trick')
events = []
audio = []
actions = []
with_audio = '--audio' in sys.argv
if with_audio:
    node.create_subscription(String,'audio_event',lambda m:audio.append((m.data,time.monotonic())),10)
    node.create_subscription(String,'action',lambda m:actions.append((m.data,time.monotonic())),10)


def check_audio(name):
    if not with_audio:
        return
    matches = [t for sound,t in audio if sound==name]
    assert len(matches)==1,(name,audio)
    if name in ('shake','beg','jump','dance','rest','wake'):
        action = {'rest':'sit','wake':'stand'}.get(name,name)
        t0 = next(t for state,t in actions if state==action)
        delay = matches[0]-t0
        print(name,'offset (s)',round(delay,3),flush=True)
        if name == 'shake':
            assert .98 <= delay <= 1.10,delay
        assert delay >= {'beg':1.1,'jump':.5}.get(name,-.1)
    if name=='jump':
        landings = [t for sound,t in audio if sound=='landing']
        assert len(landings)==1 and 0<landings[0]-matches[0]<.5,audio
        print('Touchdown after takeoff (s)',round(landings[0]-matches[0],3),flush=True)
    if name=='dance':
        start = next(t for state,t in actions if state=='dance')
        assert abs(matches[0]-start)<.25,(start,matches)
        print('Dance audio offset (s)',round(matches[0]-start,3),flush=True)
    print('Audio confirmed',name,flush=True)

node.create_subscription(String,'expression',lambda m:events.append(m.data),5)


def wait(name, timeout=20):
    end = time.monotonic()+timeout
    while time.monotonic()<end:
        rclpy.spin_once(node,timeout_sec=.1)
        if events and events[-1]==name:
            print('confirmed',name,flush=True)
            return
    raise AssertionError((name,set(events)))


def settle(seconds):
    end = time.monotonic()+seconds
    while time.monotonic()<end:
        rclpy.spin_once(node,timeout_sec=.05)


def play(name):
    events.clear()
    audio.clear()
    actions.clear()
    future = service.call_async(SetGait.Request(gait_filename=name))
    rclpy.spin_until_future_complete(node,future,timeout_sec=3)
    assert future.done() and future.result().result, future.result()


try:
    assert service.wait_for_service(timeout_sec=15)
    wait('idle')
    settle(2)
    play('sit')
    wait('rest')
    settle(2.5)
    check_audio('rest')
    play('stand')
    wait('idle')
    check_audio('wake')
    settle(3)
    for name in ('shake','beg','jump','dance'):
        play(name)
        wait(name)
        wait('idle')
        check_audio(name)
        assert 'fault' not in events, set(events)
        # A seated beg can rest on the chassis with all four foot links clear.
        if 'x' in events:
            assert name == 'beg', set(events)
            print('beg: foot-contact override',flush=True)
        settle(1.5)
    print('PASS: PyBullet action to expression and recovery',flush=True)
finally:
    node.destroy_node()
    rclpy.try_shutdown()
