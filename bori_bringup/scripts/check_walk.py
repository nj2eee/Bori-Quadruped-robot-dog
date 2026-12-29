#!/usr/bin/env python3
"""Run only against Bori simulation. Measure the physics engine, not commanded odometry."""
import math
import argparse
import time
import rclpy
from geometry_msgs.msg import PoseStamped, Twist
from sensor_msgs.msg import JointState, Imu
from pavlov_mini_msgs.msg import ContactDetection
from pavlov_mini_msgs.srv import SetGait
from protocol import ordered


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--run', action='store_true', help='Exercise the straight simulation sprint')
    args, ros_args = parser.parse_known_args()
    rclpy.init(args=ros_args)
    peak = {'tilt': 0., 'lateral': 0.}
    node = rclpy.create_node('check_walk', namespace='/bori_sim')
    vel = node.create_publisher(Twist, 'vel_cmd', 1)
    client = node.create_client(SetGait, 'set_gait')
    latest = {}
    contacts = [set() for _ in range(4)]

    def record(topic, msg):
        if topic.startswith('joints'):
            ordered(msg.name, msg.position)
        if topic == 'contact_detection' and len(msg.feet_stance) != 4:
            raise RuntimeError('Bad contact dimension')
        if topic == 'contact_detection':
            for states, stance in zip(contacts, msg.feet_stance):
                states.add(stance)
        if topic == 'ground_truth':
            q = msg.pose.orientation
            cosine = 1 - 2*(q.x*q.x+q.y*q.y)
            peak['tilt'] = max(peak['tilt'], math.degrees(math.acos(max(-1., min(1., cosine)))))
            peak['lateral'] = max(peak['lateral'], abs(msg.pose.position.y))
            if msg.pose.position.z < .09 or 1 - 2*(q.x*q.x+q.y*q.y) < .85:
                raise RuntimeError('Lost upright stance')
        latest[topic] = (time.monotonic(), msg)

    for name, cls in [('ground_truth', PoseStamped), ('imu_data', Imu),
                      ('contact_detection', ContactDetection),
                      ('joints_state', JointState), ('joints_control', JointState)]:
        node.create_subscription(cls, name, lambda msg, n=name: record(n, msg), 1)

    def gait(name):
        future = client.call_async(SetGait.Request(gait_filename=name))
        rclpy.spin_until_future_complete(node, future, timeout_sec=3)
        if not future.done() or not future.result().result:
            raise RuntimeError('Gait request failed: '+name)

    def run(seconds, speed):
        cmd = Twist()
        cmd.linear.x = speed or 0.
        end = time.monotonic()+seconds
        next_send = 0
        while time.monotonic() < end:
            if speed is not None and time.monotonic() >= next_send:
                vel.publish(cmd)
                next_send = time.monotonic()+.05
            rclpy.spin_once(node, timeout_sec=.02)
        if len(latest) != 5 or any(time.monotonic()-stamp > .5 for stamp, _ in latest.values()):
            raise RuntimeError('Missing or stale simulation output: '+str(list(latest)))
        pose = latest['ground_truth'][1].pose
        xyz = (pose.position.x, pose.position.y, pose.position.z)
        print('speed', speed, 'xyz', xyz, 'contacts', list(latest['contact_detection'][1].feet_stance), flush=True)
        if not all(map(math.isfinite, xyz)) or xyz[2] < .09:
            raise RuntimeError('Robot fell or simulation unstable')
        return xyz

    try:
        if not client.wait_for_service(timeout_sec=15):
            raise RuntimeError('Start the simulation first')
        gait('stop')
        start = run(3, 0.)
        gait('walk')
        speed = .56 if args.run else .05
        run(3, speed)
        end = run(3, speed)
        if args.run:
            run(1, 0.)
        if not all(len(states) == 2 for states in contacts):
            raise RuntimeError('Missing contact transitions')
        run(1.5, None)
        resting = latest['joints_control'][1].position
        run(.5, None)
        if max(abs(a-b) for a,b in zip(resting, latest['joints_control'][1].position)) > .001:
            raise RuntimeError('Command timeout failed')
        gait('stop')
        settled = run(2, 0.)
        rest = run(1, 0.)
        if args.run:
            print('Run: %.4f m/s, peak tilt %.2f deg, lateral %.4f m' %
                  ((end[0]-start[0])/6, peak['tilt'], peak['lateral']))
            if (peak['tilt'] > 3 or peak['lateral'] > .1 or end[0]-start[0] < 1.8
                    or math.dist(rest, settled) > .025):
                raise RuntimeError('Run outside stability envelope')
        elif abs(end[1]-start[1]) > .05 or end[0]-start[0] < .08 or math.dist(rest, settled) > .025:
            raise RuntimeError('Expected forward travel and a stable stop')
        print('PASS: forward travel %.3f m and stable stop' % (end[0]-start[0]))
    finally:
        vel.publish(Twist())
        if client.service_is_ready():
            gait('stop')
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
