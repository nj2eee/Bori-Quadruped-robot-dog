"""Distinct topic trees keep simulation commands away from real servos."""
import os
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, Shutdown
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
from launch_ros.parameter_descriptions import ParameterValue


def start(context):
    def arg(name):
        return LaunchConfiguration(name).perform(context)

    mode = arg('mode')
    namespace = 'bori_sim' if mode == 'sim' else 'bori'
    urdf = PathJoinSubstitution([FindPackageShare('pavlov_mini_description'),
                                 'urdf', 'pavlov_mini.urdf'])
    nodes = []
    hardware_profile = arg('hardware_profile') == 'true'
    face = arg('face_port')
    preview = arg('face_preview') == 'true'
    if face and mode == 'sim':
        raise ValueError('Use face_preview for simulation')
    if face:
        from os.path import realpath
        if realpath(face) == realpath(arg('port')):
            raise ValueError('The Black Pill and Teensy require separate ports')
    audio = arg('audio') == 'true'
    if audio:
        nodes.append(Node(package='bori_bringup', executable='voice.py',
                          namespace=namespace, output='screen',
                          parameters=[{'volume': float(arg('volume'))}]))
    if preview or face or audio or (mode == 'sim' and os.getenv('BORI_MOBILE') == '1'):
        nodes.append(Node(package='bori_bringup', executable='face.py',
                          namespace=namespace, output='screen',
                          parameters=[{'preview': preview,
                                       'face_port': ParameterValue(face, value_type=str)}]))
    camera_config = arg('camera_calibration')
    assisted = bool(camera_config)
    if assisted:
        if mode == 'sim':
            raise ValueError("Physical camera requires sensors or hardware mode")
        nodes.append(Node(package='bori_bringup', executable='hp_terrain.py',
                          namespace=namespace, output='screen',
                          parameters=[{'camera': ParameterValue(arg('camera'),value_type=str),
                                       'camera_calibration': ParameterValue(camera_config,value_type=str)}]))
    look = arg('pavlov_look') == 'true'
    twist = look or arg('twist_test') == 'true'
    if twist and mode != 'sim':
        raise ValueError('Twist experiment is simulation only')
    if twist and os.getenv("BORI_MOBILE") != "1":
        nodes.append(Node(package='joy', executable='game_controller_node',
                          parameters=[{'deadzone': 0.0, 'autorepeat_rate': 30.0}],
                          remappings=[('joy','/bori_sim/twist_joy')],output='screen'))
    elif not twist and mode != 'sensors':
        nodes.append(Node(package='gait_control_ros2', executable='bori_controller',
                          parameters=[{'robot_name': namespace, 'urdf_path': urdf,
                                       'vision_balance': assisted, 'hardware_profile': hardware_profile,
                                       'pack_limit_a': float(arg('pack_limit_a'))}],
                          output='screen'))
    if mode == 'sim':
        if os.getenv('BORI_SPEECH') == '1':
            nodes.append(Node(package='bori_bringup', executable='speech.py',
                              respawn=True, respawn_delay=3.,
                              prefix=arg('python'), namespace=namespace, output='screen'))
        # The mobile HTTP server lives in PyBullet. Close its companion nodes
        # when the window exits so a relaunch cannot leave two gait controllers.
        lifecycle = {'on_exit': Shutdown(reason='Mobile simulator exited')} if os.getenv('BORI_MOBILE') == '1' else {}
        nodes.append(Node(package='pavlov_mini_pybullet', executable='pavlov_mini_pybullet_node.py',
                          prefix=arg('python'), output='screen',
                          parameters=[{'robot_name': namespace, 'use_gui': arg('gui') == 'true',
                                       'balance': not hardware_profile,
                                       'face_preview': preview,
                                       'twist_test': twist, 'pavlov_look': look}], **lifecycle))
    else:
        path = arg('calibration') if mode == 'hardware' else ''
        if mode == 'hardware' and not path:
            raise ValueError('Hardware requires calibration:=/absolute/path/to/measured.json')
        nodes.append(Node(package='bori_bringup', executable='bridge.py', namespace=namespace,
                          parameters=[{'port': arg('port'), 'pack_limit_a': float(arg('pack_limit_a')),
                                       'calibration': ParameterValue(path, value_type=str)}],
                          output='screen'))
    return nodes


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('mode', default_value='sim', choices=['sim','sensors','hardware']),
        DeclareLaunchArgument('pavlov_look', default_value='false', choices=['true','false']),
        DeclareLaunchArgument('twist_test', default_value='false', choices=['true','false']),
        DeclareLaunchArgument('gui', default_value='false', choices=['true','false']),
        DeclareLaunchArgument('python', default_value='python3'),
        DeclareLaunchArgument('hardware_profile', default_value='false', choices=['true','false']),
        DeclareLaunchArgument('pack_limit_a', default_value='0.0'),
        DeclareLaunchArgument('camera', default_value='/dev/video0'),
        DeclareLaunchArgument('camera_calibration', default_value=''),
        DeclareLaunchArgument('audio', default_value='false', choices=['true','false']),
        DeclareLaunchArgument('volume', default_value='0.45'),
        DeclareLaunchArgument('face_port', default_value=''),
        DeclareLaunchArgument('face_preview', default_value='false', choices=['true','false']),
        DeclareLaunchArgument('port', default_value='/dev/ttyACM0'),
        DeclareLaunchArgument('calibration', default_value=''),
        OpaqueFunction(function=start)])
