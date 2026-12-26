"""Exercise the ROS simulator node directly, injecting a brief roll disturbance."""
import sys
from pathlib import Path

import pybullet as pb
import rclpy
from sensor_msgs.msg import JointState

sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'pavlov_mini_pybullet/scripts'))
from pavlov_mini_pybullet_node import PavlovMiniPybullet
from fall_guard import attitude


def render(node):
    from PIL import Image, ImageDraw, ImageFont
    robot = node.sim.robot
    pb.changeVisualShape(robot,-1,rgbaColor=[.95,.39,.08,1])
    x,y,_ = pb.getBasePositionAndOrientation(robot)[0]
    view = pb.computeViewMatrixFromYawPitchRoll([x,y,.135],.74,62,-16,0,2)
    projection = pb.computeProjectionMatrixFOV(44,1.6,.01,5)
    pixels = pb.getCameraImage(512,320,view,projection,shadow=1,lightDirection=[1,-2,4],
                               renderer=pb.ER_TINY_RENDERER)[2]
    image = Image.fromarray(pixels[:,:,:3].copy())
    pen = ImageDraw.Draw(image)
    font = ImageFont.truetype('DejaVuSans-Bold.ttf',15)
    pen.rectangle((0,0,512,35),fill='#102038')
    pen.text((14,8),'BORI   /   '+node.guard.state.upper(),font=font,fill='#ffbf75')
    tilt = attitude(node.motors.imu)[0]
    pen.text((496,8),f'{node.tick/240:.2f} s     Tilt {tilt:.0f}°',font=font,fill='white',anchor='ra')
    return image.quantize(128)


def run():
    rclpy.init(args=['--ros-args','-p','robot_name:=bori_sim','-p','use_gui:=false'])
    node = PavlovMiniPybullet()
    frames = []
    try:
        node.on_joint_control(JointState(name=node.joint_state.name,position=node.rest))
        peak = 0.
        for tick in range(240*11):
            if 240 <= tick < 264:
                pb.applyExternalTorque(node.sim.robot,-1,[8.,0.,0.],pb.WORLD_FRAME)
            node.step()
            peak = max(peak,attitude(node.motors.imu)[0])
            if '--gif' in sys.argv and tick%16==0:
                frames.append(render(node))
            if tick>300 and node.guard.trigger and not node.recovering:
                break
        assert peak>80 and node.guard.trigger and not node.recovering, (peak,node.guard.state)
        for _ in range(240):
            node.step()
            assert not node.recovering and attitude(node.motors.imu)[0]<7
        assert node.supported()
        print('PASS ROS node recovery, peak tilt',round(peak,1))
        if frames:
            frames.append(render(node))
            frames[0].save(sys.argv[sys.argv.index('--gif')+1],save_all=True,
                           append_images=frames[1:],duration=[70]*(len(frames)-1)+[950],loop=0)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__=='__main__':
    run()
