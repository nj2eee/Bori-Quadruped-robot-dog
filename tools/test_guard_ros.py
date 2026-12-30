"""Use an isolated /bori_sim PyBullet pair with hardware_profile and pack_limit_a=10."""
import time
import rclpy
from geometry_msgs.msg import Twist, PoseStamped
from sensor_msgs.msg import BatteryState
from pavlov_mini_msgs.msg import Terrain
from pavlov_mini_msgs.srv import SetGait
from std_msgs.msg import String


def main():
    rclpy.init()
    n = rclpy.create_node('guard_check', namespace='/bori_sim')
    state = {}
    for topic, cls in [('motion_guard', String), ('guarded_vel', Twist), ('ground_truth', PoseStamped)]:
        n.create_subscription(cls, topic, lambda m, k=topic: state.update({k: m}), 1)
    pack = n.create_publisher(BatteryState, 'pack', 1)
    terrain = n.create_publisher(Terrain, 'terrain', 1)
    vel = n.create_publisher(Twist, 'vel_cmd', 1)
    client = n.create_client(SetGait, 'set_gait')

    def walk():
        f = client.call_async(SetGait.Request(gait_filename='walk'))
        rclpy.spin_until_future_complete(n, f, timeout_sec=2.)
        return f.done() and f.result().result

    def feed(label, expected, seconds=.55, volts=12., amps=2., kind='level'):
        deadline = time.monotonic()+seconds
        due = 0.
        while time.monotonic()<deadline:
            if time.monotonic()>=due:
                stamp = n.get_clock().now().to_msg()
                if volts is not None:
                    p = BatteryState(present=True, voltage=volts, current=-amps)
                    p.header.stamp = stamp
                    pack.publish(p)
                view = Terrain(kind=kind)
                view.header.stamp = stamp
                terrain.publish(view)
                cmd = Twist()
                cmd.linear.x = .56
                vel.publish(cmd)
                due = time.monotonic()+.03
            rclpy.spin_once(n, timeout_sec=.005)
        x = state['guarded_vel'].linear.x
        pose = state['ground_truth'].pose
        print(label, state['motion_guard'].data, x, pose.position.x, flush=True)
        assert state['motion_guard'].data == label and abs(x-expected)<1e-5
        assert abs(state['guarded_vel'].angular.z) <= (.040001 if expected else 1e-6)
        assert pose.position.z>.09
        return pose.position.x

    try:
        assert client.wait_for_service(timeout_sec=8.)
        feed('pack_stop', 0., 2., None)
        assert not walk()
        start = feed('idle', 0.)
        assert walk()
        assert feed('normal', .06, 3.)-start>.03
        feed('limited', .03, volts=10.6)
        feed('limited', .03, amps=8.5)
        feed('limited', .03, kind='downhill')
        feed('normal', .06, 1.)
        for fault in [dict(amps=10.), dict(volts=10.), dict(volts=None)]:
            feed('pack_stop', 0., **fault)
            assert not walk()
            feed('idle', 0.)
            assert walk()
        print('PASS hardware command cap, travel, pack, terrain, stale data and manual restart')
    finally:
        vel.publish(Twist())
        n.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
