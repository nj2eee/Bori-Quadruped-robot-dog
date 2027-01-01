"""Moving support with only IMU feedback to the installed ROS controller."""
import argparse
import os
import time
import subprocess
from test_board import (Path, tempfile, np, pb, pybullet_data, get_package_share_directory,
                        TiltBoard, PavlovMiniSim, Actuators, targets)
from ament_index_python.packages import get_package_prefix
import rclpy
from sensor_msgs.msg import Imu, JointState


def trial(path, node, pub, commands, assisted, model):
    pb.resetSimulation()
    pb.setGravity(0,0,-9.8)
    ground = pb.loadURDF('plane.urdf')
    board = TiltBoard()
    x,y,z = board.center
    sim = PavlovMiniSim(str(path),[x,y,z+.17],[0,0,0],ground)
    motors = Actuators(sim,balance=False,model=model)
    rest = targets(motors.joints,'shake',0)
    for i,a in zip(motors.ids,rest):
        pb.resetJointState(sim.robot,i,a)
    peak = np.zeros(2)
    sent = 0
    start = time.monotonic()
    for k in range(int(board.duration*240)):
        board.move(k/240)
        # Physics supplies only the orientation and angular velocity to ROS.
        if assisted and k*100//240 != (k-1)*100//240:
            motors.sample()
            q,g = motors.imu
            msg = Imu()
            msg.header.frame_id = 'base_link'
            msg.header.stamp = node.get_clock().now().to_msg()
            msg.orientation.x,msg.orientation.y,msg.orientation.z,msg.orientation.w = q
            msg.angular_velocity.x,msg.angular_velocity.y,msg.angular_velocity.z = g
            pub.publish(msg)
            sent += 1
        if assisted:
            until = start+(k+1)/240
            while time.monotonic()<until:
                rclpy.spin_once(node,timeout_sec=max(0.,until-time.monotonic()))
        cmd = [commands[n] for n in motors.names] if assisted and commands else rest
        motors.step(cmd,stabilize=False)
        pb.stepSimulation()
        q = pb.getBasePositionAndOrientation(sim.robot)[1]
        peak = np.maximum(peak,abs(np.degrees(pb.getEulerFromQuaternion(q)[:2])))
    print('assisted',assisted,'peak roll and pitch (deg)',peak,'IMU samples',sent,flush=True)
    return peak


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--model', choices=('standard','pro','hybrid'), default='hybrid')
    model = parser.parse_args().model
    print('model', model, flush=True)
    os.environ.update(ROS_DOMAIN_ID='85',ROS_AUTOMATIC_DISCOVERY_RANGE='LOCALHOST')
    binary = Path(get_package_prefix('gait_control_ros2'))/'lib/gait_control_ros2/bori_controller'
    pkg = Path(get_package_share_directory('pavlov_mini_description'))
    urdf = pkg/'urdf/pavlov_mini.urdf'
    rclpy.init()
    node = rclpy.create_node('imu_check',namespace='/imu_test')
    pub = node.create_publisher(Imu,'imu_data',1)
    commands = {}
    node.create_subscription(JointState,'joints_control',lambda m:commands.update(zip(m.name,m.position)),1)
    process = subprocess.Popen([binary,'--ros-args','-p','robot_name:=imu_test',
                                '-p','vision_balance:=true','-p','urdf_path:='+str(urdf)])
    try:
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder)/'test.urdf'
            path.write_text(urdf.read_text().replace('package://pavlov_mini_description/',str(pkg)+'/'))
            pb.connect(pb.DIRECT)
            pb.setAdditionalSearchPath(pybullet_data.getDataPath())
            base = trial(path,node,pub,commands,False,model)
            end = time.monotonic()+6
            while not commands and time.monotonic()<end:
                rclpy.spin_once(node,timeout_sec=.1)
            assert commands
            test = trial(path,node,pub,commands,True,model)
            assert np.all(test<base), 'No improvement in body leveling'
            pb.disconnect()
    finally:
        process.terminate()
        process.wait(timeout=5)
        node.destroy_node()
        rclpy.shutdown()


if __name__=='__main__':
    main()
