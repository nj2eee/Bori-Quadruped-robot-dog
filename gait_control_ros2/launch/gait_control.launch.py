from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    description_share = FindPackageShare('pavlov_mini_description')
    controller_share = FindPackageShare('gait_control_ros2')
    return LaunchDescription([
        DeclareLaunchArgument('robot_name', default_value='pavlov_mini'),
        DeclareLaunchArgument(
            'urdf_path',
            default_value=PathJoinSubstitution([
                description_share, 'urdf', 'pavlov_mini.urdf'
            ]),
        ),
        DeclareLaunchArgument('legs_format', default_value='forward'),
        Node(
            package='gait_control_ros2',
            executable='gait_control_node',
            name='gait_control_node',
            output='screen',
            parameters=[{
                'robot_name': LaunchConfiguration('robot_name'),
                'urdf_path': LaunchConfiguration('urdf_path'),
                'legs_format': LaunchConfiguration('legs_format'),
                'gaits_dir': PathJoinSubstitution([controller_share, 'gaits']),
                'sequences_dir': PathJoinSubstitution([controller_share, 'sequences']),
            }],
        ),
    ])
