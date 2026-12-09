"""Gazebo + ROS 2 bridge for worlds/simple.sdf.

Run inside the container:  ros2 launch launch/sim.launch.py [world:=...] [gz_args:=-s]
"""
from pathlib import Path

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare

ROOT = Path(__file__).resolve().parent.parent


def generate_launch_description():
    world = LaunchConfiguration('world')
    gz_args = LaunchConfiguration('gz_args')

    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution(
            [FindPackageShare('ros_gz_sim'), 'launch', 'gz_sim.launch.py'])),
        # -r: start the simulation running instead of paused
        launch_arguments={'gz_args': ['-r ', gz_args, ' ', world]}.items(),
    )

    bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        parameters=[{
            'config_file': str(ROOT / 'config' / 'bridge.yaml'),
            'use_sim_time': True,
        }],
        output='screen',
    )

    return LaunchDescription([
        DeclareLaunchArgument('world', default_value=str(ROOT / 'worlds' / 'simple.sdf'),
                              description='SDF world file to load'),
        DeclareLaunchArgument('gz_args', default_value='',
                              description='Extra gz sim arguments, e.g. -s for no GUI'),
        gazebo,
        bridge,
    ])
