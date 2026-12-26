"""Play the complete expression set on a private ROS namespace with no body node."""
import time
import rclpy
from std_msgs.msg import String

rclpy.init()
node = rclpy.create_node('voice_test',namespace='/voice_test')
face = node.create_publisher(String,'expression',1)
action = node.create_publisher(String,'action',1)
played = []
node.create_subscription(String,'audio_event',lambda m:played.append(m.data),10)


def send(name,seconds,activity='idle'):
    end = time.monotonic()+seconds
    while time.monotonic()<end:
        action.publish(String(data=activity))
        face.publish(String(data=name))
        rclpy.spin_once(node,timeout_sec=.025)
        time.sleep(.025)


try:
    deadline = time.monotonic()+15
    while face.get_subscription_count()==0 and time.monotonic()<deadline:
        rclpy.spin_once(node,timeout_sec=.1)
    names = ['idle','walk','run','left','right','shake','beg','jump','rest','sleep','x','fault']
    for name in names:
        send(name,1.1)
    send('dance',1,'prepare:dance')
    assert 'dance' not in played
    send('dance',6.2,'dance')
    send('dance',1)
    send('idle',.5)
    print('Playback events:',played,flush=True)
    assert played == ['wake']+names[1:]+['dance']
    print('PASS: all 13 sounds once')
finally:
    node.destroy_node()
    rclpy.try_shutdown()
