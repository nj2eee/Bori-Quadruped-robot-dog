from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('robot_name', default_value='pavlov_mini'),
        Node(
            package='pavlov_mini_visualization',
            executable='pavlov_mini_visualization_node.py',
            name='pavlov_mini_visualization',
            output='screen',
            parameters=[{'robot_name': LaunchConfiguration('robot_name')}],
        ),
    ])
