"""Observe the real controller duty timer in an isolated flat simulation."""
import rclpy
from geometry_msgs.msg import Twist, PoseStamped
from std_msgs.msg import String
from pavlov_mini_msgs.srv import SetGait
from time import monotonic

rclpy.init()
node=rclpy.create_node('stress_duty',namespace='/bori_sim')
data={}
for name,cls in [('motion_guard',String),('ground_truth',PoseStamped),('guarded_vel',Twist)]:
    node.create_subscription(cls,name,lambda m,k=name:data.update({k:(monotonic(),m)}),1)
vel=node.create_publisher(Twist,'vel_cmd',1)
service=node.create_client(SetGait,'set_gait')

def gait(name):
    f=service.call_async(SetGait.Request(gait_filename=name))
    rclpy.spin_until_future_complete(node,f,timeout_sec=3)
    return f.done() and f.result().result

try:
    assert service.wait_for_service(timeout_sec=10)
    end=monotonic()+3
    while monotonic()<end:
        rclpy.spin_once(node,timeout_sec=.02)
    assert gait('walk')
    cmd=Twist()
    cmd.linear.x=.56
    start=due=monotonic()
    history=[]
    while monotonic()-start<104:
        if monotonic()>=due:
            vel.publish(cmd)
            due=monotonic()+.04
        rclpy.spin_once(node,timeout_sec=.01)
        assert len(data)==3 and all(monotonic()-t<.5 for t,_ in data.values())
        state=data['motion_guard'][1].data
        p=data['ground_truth'][1].pose.position
        assert p.z>.09
        if not history or history[-1][1]!=state:
            history.append((monotonic()-start,state))
            print(history[-1],p.x,flush=True)
    assert any(39<t<42 and s=='limited' for t,s in history)
    assert any(99<t<102 and s=='cooldown' for t,s in history)
    assert data['guarded_vel'][1].linear.x==0 and not gait('walk')
    print('PASS cooldown and refusal to restart',p.x,flush=True)
finally:
    vel.publish(Twist())
    gait('stop')
    node.destroy_node()
    rclpy.shutdown()
