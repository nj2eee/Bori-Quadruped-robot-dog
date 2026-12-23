from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    port = LaunchConfiguration('port')
    baudrate = LaunchConfiguration('baudrate')
    frame_id = LaunchConfiguration('frame_id')
    return LaunchDescription([
        DeclareLaunchArgument('port', default_value='/dev/ttyUSB0'),
        DeclareLaunchArgument('baudrate', default_value='115200'),
        DeclareLaunchArgument('frame_id', default_value='lidar_link'),
        Node(
            package='pavlov_mini_lidar',
            executable='ydlidar_node',
            name='pavlov_mini_lidar',
            output='screen',
            parameters=[{
                'port': port,
                'baudrate': ParameterValue(baudrate, value_type=int),
                'frame_id': frame_id,
                'resolution_fixed': True,
                'auto_reconnect': True,
                'reversion': False,
                'angle_min': -180.0,
                'angle_max': 180.0,
                'range_min': 0.1,
                'range_max': 12.0,
                'ignore_array': '',
                'frequency': 8.0,
                'samp_rate': 3,
                'isSingleChannel': True,
                'isTOFLidar': False,
            }],
        ),
    ])
