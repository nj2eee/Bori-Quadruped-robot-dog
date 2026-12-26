"""Exercise the two-eye preview in an isolated BORI simulation with voice enabled."""
import time
import rclpy
from std_msgs.msg import String
from geometry_msgs.msg import PoseStamped
from pavlov_mini_msgs.srv import SetGait
from pavlov_mini_msgs.msg import Terrain,ContactDetection

rclpy.init()
node = rclpy.create_node('rest_check',namespace='/bori_sim')
service = node.create_client(SetGait,'trick')
motion = node.create_publisher(String,'scene_motion',1)
terrain = node.create_publisher(Terrain,'terrain',1)
eyes, sounds, poses, support = [], [], [], []
node.create_subscription(String,'expression',lambda m:eyes.append(m.data),5)
node.create_subscription(String,'audio_event',lambda m:sounds.append(m.data),10)
node.create_subscription(PoseStamped,'ground_truth',lambda m:poses.append(m.pose.position),5)
node.create_subscription(ContactDetection,'contact_detection',lambda m:support.append(any(m.feet_stance)),5)


def spin(seconds):
    end = time.monotonic()+seconds
    while time.monotonic()<end:
        rclpy.spin_once(node,timeout_sec=.03)


def request(name):
    f = service.call_async(SetGait.Request(gait_filename=name))
    rclpy.spin_until_future_complete(node,f,timeout_sec=3)
    assert f.done() and f.result().result, f.result()


try:
    assert service.wait_for_service(timeout_sec=15)
    spin(2)
    request('sit')
    spin(4)
    assert eyes[-1]=='rest',eyes[-1:]
    poses.clear()
    support.clear()
    motion.publish(String(data='right'))
    spin(2.5)
    span = max(p.y for p in poses)-min(p.y for p in poses)
    print('Glance travel (mm)',round(span*1000,2),'audio',sounds,flush=True)
    # A glance must no longer shift the body. Allow submillimetre contact jitter.
    assert span < .001 and support and all(support),span
    assert 'look_right' in eyes and eyes[-1]=='rest'
    assert set(sounds).intersection(('coo','peep','trill'))
    spin(7)
    assert 'rest_dash' in eyes and 'jump' not in sounds, (eyes[-1:], sounds)
    print('Verified resting dashes without jump audio')
    request('stand')
    spin(4)
    for kind in ('stairs','uphill','downhill'):
        sounds.clear()
        for _ in range(5):
            terrain.publish(Terrain(kind=kind))
            spin(.12)
        assert eyes[-1]=='worried' and sounds.count('worried')==1,(kind,eyes[-1],sounds)
        spin(1.2)
        assert eyes[-1]=='idle'
    print('PASS: simulated rest, glance, chirp and terrain alerts')
finally:
    node.destroy_node()
    rclpy.try_shutdown()
