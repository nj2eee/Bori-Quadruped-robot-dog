from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('robot_name', default_value='pavlov_mini'),
        DeclareLaunchArgument('use_gui', default_value='false'),
        DeclareLaunchArgument('servo_model', default_value='hybrid'),
        DeclareLaunchArgument('pro_joint', default_value='hip2'),
        DeclareLaunchArgument(
            'urdf_file',
            default_value=PathJoinSubstitution([
                FindPackageShare('pavlov_mini_description'), 'urdf', 'pavlov_mini.urdf'
            ]),
        ),
        Node(
            package='pavlov_mini_pybullet',
            executable='pavlov_mini_pybullet_node.py',
            prefix='python3',
            name='pavlov_mini_pybullet',
            output='screen',
            parameters=[{
                'robot_name': LaunchConfiguration('robot_name'),
                'use_gui': ParameterValue(LaunchConfiguration('use_gui'), value_type=bool),
                'urdf_file': LaunchConfiguration('urdf_file'),
                'servo_model': LaunchConfiguration('servo_model'),
                'pro_joint': LaunchConfiguration('pro_joint'),
            }],
        ),
    ])
