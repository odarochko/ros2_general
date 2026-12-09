"""Localization with ROS 2 tools, for the robot ./sim.sh started, in one or more modes at once.

Run inside the container (camera and lidar need a world with features: hall, office or warehouse):
  ros2 launch launch/localization.launch.py [modes:=all|<mode>[,<mode>...]] [rviz:=true] [eval:=true]

A mode is the sensors it fuses, joined by '_' (any combination of camera, imu, lidar, wheels).
Each sensor source is started once and shared by every mode that uses it:
  camera  rtabmap_odom rgbd_odometry: visual odometry from the RGB-D camera -> /localization/source/camera
  lidar   rtabmap_odom icp_odometry: scan matching on the 2D lidar         -> /localization/source/lidar
  wheels  Gazebo's wheel odometry /odom, given a covariance                -> /localization/source/wheels
  imu     the IMU's gyro, /imu
Each mode is a robot_localization EKF that fuses the velocities of its sources into
/localization/<mode>/odom (odom frame, starting at zero). The estimates are published as topics
only: the odom -> base TF stays Gazebo's wheel odometry. localization_eval scores every mode
against Gazebo's ground truth and publishes /localization/<mode>/path for RViz.
"""
from pathlib import Path

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

ROOT = Path(__file__).resolve().parent.parent
BASE_FRAME = 'base_link'  # sim.launch.py publishes every robot's base frame under this name

MODES = ['camera', 'camera_imu', 'lidar', 'wheels', 'camera_wheels', 'lidar_wheels',
         'camera_lidar_wheels', 'camera_imu_lidar_wheels']

# What each source gives the EKF: (input kind, topic, fused fields). Fields are in robot_localization
# order: x y z, roll pitch yaw, vx vy vz, vroll vpitch vyaw, ax ay az.
VELOCITY = [False] * 6 + [True, True, False, False, False, True] + [False] * 3  # vx, vy, vyaw
GYRO_Z = [False] * 11 + [True] + [False] * 3                                    # vyaw
SOURCES = {
    'camera': ('odom', '/localization/source/camera', VELOCITY),
    'imu': ('imu', '/imu', GYRO_Z),
    'lidar': ('odom', '/localization/source/lidar', VELOCITY),
    'wheels': ('odom', '/localization/source/wheels', VELOCITY),
}

EKF = {
    'frequency': 30.0,
    'two_d_mode': True,         # ground robots: x, y, yaw only
    'publish_tf': False,        # Gazebo's wheel odometry already publishes odom -> base frame
    'map_frame': 'map',
    'odom_frame': 'odom',
    'base_link_frame': BASE_FRAME,
    'world_frame': 'odom',
    'use_sim_time': True,
}

RTABMAP = {  # shared by both rtabmap odometry nodes; rtabmap's own settings are strings
    'frame_id': BASE_FRAME,
    'odom_frame_id': 'odom',
    'publish_tf': False,
    'wait_for_transform': 0.2,
    'use_sim_time': True,
    'Reg/Force3DoF': 'true',        # ground robots: x, y, yaw only
    'Odom/ResetCountdown': '1',     # when tracking is lost, restart instead of staying lost
}
CAMERA_ODOMETRY = {
    **RTABMAP,
    'approx_sync': False,           # Gazebo stamps the image, depth and info of a frame alike
}
LIDAR_ODOMETRY = {  # 2D scan matching, after rtabmap's examples for 2D lidars
    **RTABMAP,
    'Icp/PointToPlane': 'true',
    'Icp/Iterations': '10',
    'Icp/VoxelSize': '0.05',
    'Icp/Epsilon': '0.001',
    'Icp/PointToPlaneK': '20',
    'Icp/PointToPlaneRadius': '0',
    'Icp/MaxTranslation': '2',
    'Icp/MaxCorrespondenceDistance': '0.5',
    'Icp/Strategy': '1',
    'Icp/OutlierRatio': '0.7',
    'Icp/CorrespondenceRatio': '0.2',
    'Odom/ScanKeyFrameThr': '0.6',
    'OdomF2M/ScanSubtractRadius': '0.05',
    'OdomF2M/ScanMaxSize': '15000',
}


def parse_modes(value):
    modes = MODES if value == 'all' else [m.strip() for m in value.split(',') if m.strip()]
    bad = [m for m in modes if any(s not in SOURCES for s in m.split('_'))]
    if bad or not modes:
        raise RuntimeError(f"modes:={value}: {', '.join(bad) or 'no mode'} not valid. A mode joins "
                           f"{', '.join(SOURCES)} with '_', e.g. {', '.join(MODES)}; or all")
    return modes


def ekf_parameters(mode):
    params, count = dict(EKF), {'odom': 0, 'imu': 0}
    for sensor in mode.split('_'):
        kind, topic, fields = SOURCES[sensor]
        key = f'{kind}{count[kind]}'
        count[kind] += 1
        params[key] = topic
        params[f'{key}_config'] = fields
    return params


def setup(context):
    modes = parse_modes(LaunchConfiguration('modes').perform(context))
    sensors = {s for mode in modes for s in mode.split('_')}
    actions = []

    if 'camera' in sensors:
        actions.append(Node(
            package='rtabmap_odom', executable='rgbd_odometry',
            namespace='localization/camera_odometry', parameters=[CAMERA_ODOMETRY],
            remappings=[('rgb/image', '/camera/image'), ('depth/image', '/camera/depth_image'),
                        ('rgb/camera_info', '/camera/camera_info'),
                        ('odom', '/localization/source/camera')],
            output='screen'))
    if 'lidar' in sensors:
        actions.append(Node(
            package='rtabmap_odom', executable='icp_odometry',
            namespace='localization/lidar_odometry', parameters=[LIDAR_ODOMETRY],
            remappings=[('scan', '/scan'), ('odom', '/localization/source/lidar')],
            output='screen'))
    if 'wheels' in sensors:
        actions.append(ExecuteProcess(
            cmd=['python3', str(ROOT / 'scripts' / 'wheel_odom_covariance.py'), '--ros-args',
                 '-p', 'use_sim_time:=true',
                 '-r', 'input:=/odom', '-r', 'output:=/localization/source/wheels'],
            output='screen'))

    for mode in modes:
        actions.append(Node(
            package='robot_localization', executable='ekf_node', name='ekf',
            namespace=f'localization/{mode}', parameters=[ekf_parameters(mode)],
            remappings=[('odometry/filtered', f'/localization/{mode}/odom')],
            output='screen'))

    if LaunchConfiguration('eval').perform(context).lower() == 'true':
        actions.append(ExecuteProcess(
            cmd=['python3', str(ROOT / 'scripts' / 'localization_eval.py'), '--ros-args',
                 '-p', 'use_sim_time:=true', '-p', f'modes:=[{", ".join(modes)}]'],
            output='screen'))
    if LaunchConfiguration('rviz').perform(context).lower() == 'true':
        actions.append(Node(
            package='rviz2', executable='rviz2',
            arguments=['-d', str(ROOT / 'config' / 'localization.rviz')],
            parameters=[{'use_sim_time': True}]))
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('modes', default_value='all',
                              description=f"all, or comma-separated modes: {', '.join(MODES)} "
                                          f"(any '_'-joined combination of {', '.join(SOURCES)})"),
        DeclareLaunchArgument('rviz', default_value='true',
                              description='Show estimated paths against ground truth in RViz'),
        DeclareLaunchArgument('eval', default_value='true',
                              description='Log each mode\'s error against ground truth every 5 s'),
        OpaqueFunction(function=setup),
    ])
