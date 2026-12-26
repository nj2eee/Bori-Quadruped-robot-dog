"""Exercise the ROS simulation service while monitoring actual motion."""
import time
import math
import rclpy
from geometry_msgs.msg import PoseStamped, Twist
from std_msgs.msg import String
from pavlov_mini_msgs.srv import SetGait
from pavlov_mini_msgs.msg import ContactDetection


def main():
    rclpy.init()
    node = rclpy.create_node('check_tricks',namespace='/bori_sim')
    service = node.create_client(SetGait,'trick')
    gait = node.create_client(SetGait,'set_gait')
    vel = node.create_publisher(Twist,'vel_cmd',1)
    states, poses, feet = [], [], []
    node.create_subscription(String,'action',lambda m: states.append(m.data),1)
    node.create_subscription(PoseStamped,'ground_truth',lambda m: poses.append(m.pose),1)
    node.create_subscription(ContactDetection,'contact_detection',lambda m: feet.append(list(m.feet_stance)),1)

    def spin(seconds):
        end = time.monotonic()+seconds
        while time.monotonic()<end:
            rclpy.spin_once(node,timeout_sec=.02)

    def request(name, client=service):
        future = client.call_async(SetGait.Request(gait_filename=name))
        rclpy.spin_until_future_complete(node,future,timeout_sec=3)
        assert future.done()
        return future.result()

    try:
        assert service.wait_for_service(timeout_sec=15)
        spin(2)
        assert not request('invalid').result
        assert not request('stand').result
        assert request('sit').result
        assert not request('jump').result
        spin(2)
        poses.clear()
        feet.clear()
        spin(4)
        assert states[-1]=='sit' and len(poses)>100 and len(feet)>100
        print('sit height',min(p.position.z for p in poses),max(p.position.z for p in poses),
              'paw contact fractions',[sum(f[i] for f in feet)/len(feet) for i in range(4)],flush=True)
        assert all(.095<p.position.z<.12 and p.orientation.x**2+p.orientation.y**2<.001 for p in poses)
        assert all(any(f[i] for f in feet[j:j+12]) for i in range(4) for j in range(0,len(feet)-11,12))
        assert request('walk',gait).result
        for x,y,z in [(.16,0.,0.),(-.16,0.,0.),(0.,.07,0.),(0.,0.,.65)]:
            start = poses[-1]
            poses.clear()
            feet.clear()
            cmd = Twist()
            cmd.linear.x,cmd.linear.y,cmd.angular.z = x,y,z
            for _ in range(40):
                vel.publish(cmd)
                spin(.05)
            vel.publish(Twist())
            spin(.8)
            end = poses[-1]
            dx,dy = end.position.x-start.position.x,end.position.y-start.position.y
            turn = end.orientation.z-start.orientation.z
            print('crawl',x,y,z,'dx dy quaternion dz',dx,dy,turn,
                  'height',min(p.position.z for p in poses),max(p.position.z for p in poses),flush=True)
            assert states[-1]=='sit' and all(.09<p.position.z<.125 for p in poses)
            assert all(len({f[i] for f in feet})==2 for i in range(4))
            assert x*dx+y*dy+z*turn>.001
        assert request('stop',gait).result
        spin(.6)
        assert poses[-1].position.z<.12
        assert request('stand').result
        spin(2.5)
        assert states[-1]=='idle' and poses[-1].position.z>.145
        for name in ('shake','beg','jump','dance'):
            states.clear()
            poses.clear()
            feet.clear()
            result = request(name)
            assert result.result, result.info
            assert not request(name).result
            deadline = time.monotonic()+15
            while name not in states or states[-1]!='idle':
                assert time.monotonic()<deadline, name
                spin(.1)
            spin(1)
            q = poses[-1].orientation
            angle = math.degrees(math.acos(min(1,1-2*(q.x*q.x+q.y*q.y))))
            print(name, 'samples',len(poses),'end tilt',angle,'peak z',max(p.position.z for p in poses),
                  'no feet',sum(not any(f) for f in feet),flush=True)
            assert angle<5 and poses[-1].position.z>.14 and all(any(f[i] for f in feet[-20:]) for i in range(4))
            if name=='jump':
                assert sum(not any(f) for f in feet)>=2 and max(p.position.z for p in poses)>.172
            elif name=='dance':
                assert max(p.position.y for p in poses)-min(p.position.y for p in poses)>.015
                assert all(any(f) for f in feet)
            elif name=='shake':
                assert feet.count([False,True,True,True])>40
            else:
                assert sum(not any(f[:2]) and all(f[2:]) for f in feet)>40
                assert min(p.orientation.y for p in poses)<-.14
        print('PASS: all tricks and recovery')
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__=='__main__':
    main()
