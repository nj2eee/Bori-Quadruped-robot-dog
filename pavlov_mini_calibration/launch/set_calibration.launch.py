from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        Node(
            package='pavlov_mini_calibration',
            executable='set_calibration_node.py',
            name='set_calibration_node',
            output='screen',
        )
    ])
