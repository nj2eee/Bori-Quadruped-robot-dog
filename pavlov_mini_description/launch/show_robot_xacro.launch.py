from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import Command, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    pkg_share = FindPackageShare('pavlov_mini_description')
    xacro_file = LaunchConfiguration('xacro_file')

    return LaunchDescription([
        DeclareLaunchArgument(
            'xacro_file',
            default_value=PathJoinSubstitution(
                [pkg_share, 'urdf', 'pavlov_mini.urdf']
            ),
            description='Path to the URDF or Xacro model file',
        ),
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            name='robot_state_publisher',
            output='screen',
            parameters=[{
                'robot_description': ParameterValue(
                    Command(['xacro ', xacro_file]), value_type=str
                ),
                'publish_frequency': 100.0,
            }],
            remappings=[('joint_states', '/pavlov_mini/joints_state')],
        ),
        Node(
            package='joint_state_publisher',
            executable='joint_state_publisher',
            name='joint_state_publisher',
            output='screen',
            remappings=[('joint_states', '/pavlov_mini/joints_state')],
        ),
        Node(
            package='rviz2',
            executable='rviz2',
            name='rviz2',
        additional_env={'DISPLAY': ':0', 'QT_ENABLE_HIGHDPI_SCALING': '0'},
            output='screen',
            arguments=[
                '-d',
                PathJoinSubstitution([pkg_share, 'rviz', 'show_model.rviz']),
            ],
        ),
    ])
