"""Nav2 for the robot ./sim.sh started: send goals with RViz's "Nav2 Goal" tool.

Run inside the container:
  ros2 launch launch/nav2.launch.py [map:=<name>|<file.yaml>|slam] [robot:=<name>]
                                    [x:=0 y:=0 yaw:=0] [rviz:=true]

  map:=<name>  a map saved with ./slam.sh save, maps/<name>.yaml (default: the running world's
               name, e.g. maps/hall.yaml). AMCL localizes the robot on it with the lidar,
               starting from x, y, yaw: the spawn pose, as the map frame is the world frame when
               the map was built from the spawn pose at the origin.
  map:=slam    no saved map: SLAM (launch/slam.launch.py, slam_method:=lidar by default) maps
               while Nav2 drives.

The robot is found in the running world (gz model --list), or given with robot:=; its footprint
and speeds come from config/nav2.yaml, merged over Nav2's default parameters.
"""
import subprocess
import tempfile
from pathlib import Path

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, IncludeLaunchDescription, LogInfo,
                            OpaqueFunction)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

ROOT = Path(__file__).resolve().parent.parent
MAPS = ROOT / 'maps'
NAV2_BRINGUP = Path(get_package_share_directory('nav2_bringup'))


def gz(*args):
    try:
        return subprocess.run(['gz', *args], capture_output=True, text=True, timeout=30).stdout
    except (OSError, subprocess.TimeoutExpired):
        return ''


def running_world():
    """Name of the world Gazebo is running, from its services (/world/<name>/...)."""
    for line in gz('service', '-l').splitlines():
        if line.startswith('/world/'):
            return line.split('/')[2]
    return None


def running_models():
    return [line.strip()[2:] for line in gz('model', '--list').splitlines()
            if line.strip().startswith('- ')]


def merge(base, extra):
    for key, value in extra.items():
        if isinstance(value, dict) and isinstance(base.get(key), dict):
            merge(base[key], value)
        else:
            base[key] = value
    return base


def map_file(value):
    if value == '':
        world = running_world()
        if world is None:
            raise RuntimeError('map:= not given and no Gazebo world is running: start ./sim.sh '
                               'first, or pass map:=<name>')
        value = world
    path = Path(value) if value.endswith('.yaml') else MAPS / f'{value}.yaml'
    if not path.is_file():
        saved = ', '.join(sorted(p.stem for p in MAPS.glob('*.yaml'))) or 'none'
        raise RuntimeError(f'{path} not found (saved maps: {saved}). Build one with ./slam.sh and '
                           './slam.sh save, or pass map:=slam to map while navigating')
    return path


def nav2_parameters(robot, x, y, yaw):
    """Nav2's default parameters with config/nav2.yaml's common and per-robot settings."""
    config = yaml.safe_load((ROOT / 'config' / 'nav2.yaml').read_text())
    params = yaml.safe_load((NAV2_BRINGUP / 'params' / 'nav2_params.yaml').read_text())
    merge(params, config['common'])
    r = config['robots'][robot]

    for name in ('local_costmap', 'global_costmap'):
        costmap = params[name][name]['ros__parameters']
        if 'footprint' in r:
            costmap['footprint'] = str(r['footprint'])
        else:
            costmap['robot_radius'] = r['radius']
        costmap['inflation_layer']['inflation_radius'] = r['inflation_radius']
    speed, turn = r['max_speed'], r['max_turn']
    mppi = params['controller_server']['ros__parameters']['FollowPath']
    mppi.update(vx_max=speed, vx_min=-speed / 2, wz_max=turn)
    smoother = params['velocity_smoother']['ros__parameters']
    smoother.update(max_velocity=[speed, 0.0, turn], min_velocity=[-speed / 2, 0.0, -turn])
    params['behavior_server']['ros__parameters']['max_rotational_vel'] = turn
    params['amcl']['ros__parameters']['initial_pose'] = {'x': x, 'y': y, 'z': 0.0, 'yaw': yaw}

    out = Path(tempfile.gettempdir()) / f'nav2_params_{robot}.yaml'
    out.write_text(yaml.safe_dump(params, sort_keys=False))
    return out


def setup(context):
    arg = lambda name: LaunchConfiguration(name).perform(context)
    robots = [r for r in yaml.safe_load((ROOT / 'config' / 'nav2.yaml').read_text())['robots']
              if r != 'default']
    actions = []

    robot = arg('robot')
    if robot == '':
        found = [m for m in running_models() if m in robots]
        robot = found[0] if found else 'default'
        actions.append(LogInfo(msg=f'Nav2 for robot: {robot}' + (
            '' if found else ' (no known robot in the running world: generic footprint and '
                             'speeds; pass robot:= to pick one)')))
    elif robot not in robots + ['default']:
        raise RuntimeError(f"robot:={robot}: not in config/nav2.yaml. Use one of: "
                           f"{', '.join(robots)}, default")
    params = str(nav2_parameters(robot, *(float(arg(k)) for k in ('x', 'y', 'yaw'))))

    common = {'use_sim_time': 'true', 'params_file': params, 'autostart': 'true'}
    if arg('map') == 'slam':
        actions.append(IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(ROOT / 'launch' / 'slam.launch.py')),
            launch_arguments={'method': arg('slam_method'), 'rviz': 'false'}.items()))
    else:
        actions.append(IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(NAV2_BRINGUP / 'launch' / 'localization_launch.py')),
            launch_arguments={**common, 'map': str(map_file(arg('map')))}.items()))
    actions.append(IncludeLaunchDescription(
        PythonLaunchDescriptionSource(str(NAV2_BRINGUP / 'launch' / 'navigation_launch.py')),
        launch_arguments=common.items()))

    if arg('rviz').lower() == 'true':
        actions.append(Node(
            package='rviz2', executable='rviz2',
            arguments=['-d', str(NAV2_BRINGUP / 'rviz' / 'nav2_default_view.rviz')],
            parameters=[{'use_sim_time': True}]))
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('map', default_value='',
                              description='Saved map: a name in maps/ or a .yaml path (default: '
                                          'the running world\'s name); or slam to map while '
                                          'navigating'),
        DeclareLaunchArgument('slam_method', default_value='lidar',
                              description='With map:=slam: lidar, camera or camera_lidar'),
        DeclareLaunchArgument('robot', default_value='',
                              description='Footprint and speeds from config/nav2.yaml (default: '
                                          'the robot in the running world)'),
        DeclareLaunchArgument('x', default_value='0.0', description='Initial pose x on the map (m)'),
        DeclareLaunchArgument('y', default_value='0.0', description='Initial pose y on the map (m)'),
        DeclareLaunchArgument('yaw', default_value='0.0',
                              description='Initial pose yaw on the map (rad)'),
        DeclareLaunchArgument('rviz', default_value='true',
                              description='RViz with the Nav2 panel and goal tool'),
        OpaqueFunction(function=setup),
    ])
