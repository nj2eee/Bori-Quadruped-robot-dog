from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import SetRemap
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    map_file = LaunchConfiguration('map')
    params_file = LaunchConfiguration('params_file')
    use_sim_time = LaunchConfiguration('use_sim_time')
    cmd_vel_topic = LaunchConfiguration('cmd_vel_topic')
    nav2_bringup = FindPackageShare('nav2_bringup')
    default_params = PathJoinSubstitution([FindPackageShare('pavlov_mini_2dnav'), 'config', 'nav2_params.yaml'])
    bringup = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution([nav2_bringup, 'launch', 'bringup_launch.py'])),
        launch_arguments={
            'map': map_file,
            'params_file': params_file,
            'use_sim_time': use_sim_time,
            'autostart': 'true',
        }.items(),
    )
    return LaunchDescription([
        DeclareLaunchArgument('map', description='Full path to a Nav2 map YAML file (required; this repo has no map).'),
        DeclareLaunchArgument('params_file', default_value=default_params, description='Nav2 parameter file.'),
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument('cmd_vel_topic', default_value='/pavlov_mini/vel_cmd'),
        GroupAction(actions=[SetRemap(src='cmd_vel', dst=cmd_vel_topic), bringup]),
    ])
