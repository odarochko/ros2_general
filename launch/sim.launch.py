"""Gazebo + ROS 2 bridge, with a robot spawned into the world.

Run inside the container:
  ros2 launch launch/sim.launch.py [robot:=husky] [x:=0 y:=0 z:=0 yaw:=0] [world:=...] [gz_args:=-s]
"""
from pathlib import Path

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare

ROOT = Path(__file__).resolve().parent.parent
ROBOTS = ROOT / 'robots'


def robot_names():
    return sorted(p.stem for p in ROBOTS.glob('*.sdf'))


def spawn_robot(context):
    """Spawn robots/<robot>.sdf, or the SDF file robot:= points to, once the world is up."""
    robot = LaunchConfiguration('robot').perform(context)
    sdf = Path(robot) if robot.endswith('.sdf') else ROBOTS / f'{robot}.sdf'
    if not sdf.is_file():
        raise RuntimeError(f"robot:={robot}: {sdf} not found. "
                           f"Available: {', '.join(robot_names())}, or a path to an .sdf file")
    return [Node(
        package='ros_gz_sim',
        executable='create',  # waits for the world, then spawns the model
        arguments=['-file', str(sdf),
                   '-x', LaunchConfiguration('x'), '-y', LaunchConfiguration('y'),
                   '-z', LaunchConfiguration('z'), '-Y', LaunchConfiguration('yaw')],
        output='screen',
    )]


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
        DeclareLaunchArgument('robot', default_value='simple_ugv',
                              description=f"Robot to spawn: {', '.join(robot_names())} "
                                          '(files in robots/), or a path to an .sdf model file'),
        DeclareLaunchArgument('x', default_value='0.0', description='Spawn x (m)'),
        DeclareLaunchArgument('y', default_value='0.0', description='Spawn y (m)'),
        DeclareLaunchArgument('z', default_value='0.0', description='Spawn z (m)'),
        DeclareLaunchArgument('yaw', default_value='0.0', description='Spawn yaw (rad)'),
        DeclareLaunchArgument('gz_args', default_value='',
                              description='Extra gz sim arguments, e.g. -s for no GUI'),
        # First, so an unknown robot fails before Gazebo starts.
        OpaqueFunction(function=spawn_robot),
        gazebo,
        bridge,
    ])
