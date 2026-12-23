"""Start Gazebo Sim with the Pavlov Mini on the legacy flat maze world."""
from launch import LaunchDescription
from launch.actions import ExecuteProcess, IncludeLaunchDescription, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


PACKAGE = 'pavlov_mini_gazebo_ros2'


def generate_launch_description():
    package_share = FindPackageShare(PACKAGE)
    world_file = PathJoinSubstitution([package_share, 'worlds', 'maze.sdf'])
    robot_file = PathJoinSubstitution([package_share, 'urdf', 'pavlov_mini.urdf'])
    spawn_launch = PathJoinSubstitution([
        FindPackageShare('ros_gz_sim'), 'launch', 'gz_spawn_model.launch.py'
    ])

    gazebo = ExecuteProcess(
        cmd=['gz', 'sim', '--render-engine', 'ogre', '-r', '-v', '3', world_file],
        output='screen',
    )
    spawn_robot = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(spawn_launch),
        launch_arguments={
            'world': 'maze',
            'file': robot_file,
            'entity_name': 'pavlov_mini',
            'x': '0.0',
            'y': '0.0',
            'z': '0.25',
            'allow_renaming': 'false',
        }.items(),
    )

    return LaunchDescription([
        gazebo,
        TimerAction(period=5.0, actions=[spawn_robot]),
    ])
