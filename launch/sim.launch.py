"""Gazebo + ROS 2 bridge, with a robot spawned into the world.

Run inside the container:
  ros2 launch launch/sim.launch.py [robot:=husky] [world:=depot] [x:=0 y:=0 z:=0 yaw:=0] [gz_args:=-s]
"""
import math
import xml.etree.ElementTree as ET
from pathlib import Path

from launch import LaunchDescription
from launch.actions import (AppendEnvironmentVariable, DeclareLaunchArgument,
                            IncludeLaunchDescription, OpaqueFunction)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare

ROOT = Path(__file__).resolve().parent.parent
ROBOTS = ROOT / 'robots'
WORLDS = ROOT / 'worlds'
SENSOR_KIT = ROOT / 'models' / 'sensor_kit' / 'model.sdf'
# camera_link (x forward) -> camera_optical_frame (z forward, x right, y down)
OPTICAL_RPY = (-math.pi / 2, 0.0, -math.pi / 2)


def names(folder):
    return sorted(p.stem for p in folder.glob('*.sdf'))


def resolve(kind, value, folder):
    """A name from folder/ (robots/, worlds/) or a path to an .sdf file."""
    path = Path(value) if value.endswith('.sdf') else folder / f'{value}.sdf'
    if not path.is_file():
        raise RuntimeError(f"{kind}:={value}: {path} not found. "
                           f"Available: {', '.join(names(folder))}, or a path to an .sdf file")
    return path


def pose(text):
    v = [float(x) for x in (text or '').split()] or [0.0] * 6
    return tuple(v[:3]), tuple(v[3:])


def sensor_frames(robot_sdf):
    """Fixed TF frames of the robot's sensor kit as (parent, child, xyz, rpy).

    Read from the robot's <include> of model://sensor_kit (its pose relative to the base link)
    and the kit's sensors (their poses and <gz_frame_id>). The base link is also published as
    base_link, so localization uses the same frame name for every robot.
    """
    model = ET.parse(robot_sdf).getroot().find('model')
    kit = next((i for i in model.iter('include')
                if (i.findtext('uri') or '').strip() == 'model://sensor_kit'), None)
    if kit is None:
        return []
    base = kit.find('pose').get('relative_to')
    frames = [(base, 'sensor_mount', *pose(kit.findtext('pose')))]
    if base != 'base_link':
        frames.append((base, 'base_link', (0, 0, 0), (0, 0, 0)))
    for sensor in ET.parse(SENSOR_KIT).getroot().iter('sensor'):
        frame = sensor.findtext('gz_frame_id')
        xyz, rpy = pose(sensor.findtext('pose'))
        if frame.endswith('_optical_frame'):
            body = frame.removesuffix('_optical_frame') + '_link'
            frames += [('sensor_mount', body, xyz, rpy), (body, frame, (0, 0, 0), OPTICAL_RPY)]
        else:
            frames.append(('sensor_mount', frame, xyz, rpy))
    return frames


def urdf(frames):
    links = dict.fromkeys(f for parent, child, _, _ in frames for f in (parent, child))
    lines = ['<robot name="sensor_frames">'] + [f'  <link name="{link}"/>' for link in links]
    for parent, child, xyz, rpy in frames:
        lines.append(f'  <joint name="{child}_joint" type="fixed"><parent link="{parent}"/>'
                     f'<child link="{child}"/><origin xyz="{" ".join(map(str, xyz))}" '
                     f'rpy="{" ".join(map(str, rpy))}"/></joint>')
    return '\n'.join(lines + ['</robot>'])


def setup(context):
    """Gazebo with the world, the robot spawned once the world is up, and its sensor frames."""
    world = resolve('world', LaunchConfiguration('world').perform(context), WORLDS)
    robot = resolve('robot', LaunchConfiguration('robot').perform(context), ROBOTS)

    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution(
            [FindPackageShare('ros_gz_sim'), 'launch', 'gz_sim.launch.py'])),
        # -r: start the simulation running instead of paused
        launch_arguments={'gz_args': ['-r ', LaunchConfiguration('gz_args'), ' ', str(world)]}.items(),
    )
    spawn = Node(
        package='ros_gz_sim',
        executable='create',  # waits for the world, then spawns the model
        arguments=['-file', str(robot),
                   '-x', LaunchConfiguration('x'), '-y', LaunchConfiguration('y'),
                   '-z', LaunchConfiguration('z'), '-Y', LaunchConfiguration('yaw')],
        output='screen',
    )
    actions = [spawn, gazebo]
    frames = sensor_frames(robot)
    if frames:
        actions.append(Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            parameters=[{'robot_description': urdf(frames), 'use_sim_time': True}],
        ))
    return actions


def generate_launch_description():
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
        DeclareLaunchArgument('world', default_value='simple',
                              description=f"World: {', '.join(names(WORLDS))} "
                                          '(files in worlds/), or a path to an .sdf world file'),
        DeclareLaunchArgument('robot', default_value='simple_ugv',
                              description=f"Robot to spawn: {', '.join(names(ROBOTS))} "
                                          '(files in robots/), or a path to an .sdf model file'),
        DeclareLaunchArgument('x', default_value='0.0', description='Spawn x (m)'),
        DeclareLaunchArgument('y', default_value='0.0', description='Spawn y (m)'),
        DeclareLaunchArgument('z', default_value='0.0', description='Spawn z (m)'),
        DeclareLaunchArgument('yaw', default_value='0.0', description='Spawn yaw (rad)'),
        DeclareLaunchArgument('gz_args', default_value='',
                              description='Extra gz sim arguments, e.g. -s for no GUI'),
        # model://sensor_kit and other models in models/
        AppendEnvironmentVariable('GZ_SIM_RESOURCE_PATH', str(ROOT / 'models')),
        # First, so an unknown robot or world fails before Gazebo starts.
        OpaqueFunction(function=setup),
        bridge,
    ])
