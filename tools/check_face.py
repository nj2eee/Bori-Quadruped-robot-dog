"""Run on an isolated PyBullet domain with face_preview:=true. Never addresses /bori."""
import time
import rclpy
from std_msgs.msg import String
from pavlov_mini_msgs.srv import SetGait

rclpy.init()
node = rclpy.create_node('check_face',namespace='/bori_sim')
service = node.create_client(SetGait,'trick')
events = []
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
    play('stand')
    wait('idle')
    settle(3)
    for name in ('shake','beg','jump','dance'):
        play(name)
        wait(name)
        wait('idle')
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
