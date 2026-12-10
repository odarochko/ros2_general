"""SLAM for the robot ./sim.sh started: builds a 2D occupancy map on /map and publishes map -> odom.

Run inside the container (SLAM needs a world with features: hall, office or warehouse):
  ros2 launch launch/slam.launch.py [method:=lidar|camera|camera_lidar|orbslam3|dpvo]
                                          [rviz:=true]

  lidar         slam_toolbox: 2D lidar scan matching with loop closure (the usual choice for Nav2)
  camera        rtabmap: RGB-D visual SLAM; the map's obstacles come from the depth image
  camera_lidar  rtabmap: RGB-D visual loop closure, links refined and map built from the lidar
  orbslam3      ORB-SLAM3: RGB-D visual SLAM (orbslam3/); no occupancy grid, the pose only
  dpvo          DPVO: learned monocular visual odometry on the GPU, scaled by the depth image,
                checked against wheel odometry (dpvo/); no occupancy grid, the pose only

Every method publishes map -> odom, correcting the drift of Gazebo's wheel odometry
(odom -> base_link); slam_toolbox and rtabmap also take the motion between their updates from it,
ORB-SLAM3 and DPVO track every image by themselves.
Save the map for Nav2 with ./slam.sh save (nav2_map_server map_saver_cli).
"""
from pathlib import Path

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare

ROOT = Path(__file__).resolve().parent.parent
METHODS = ['lidar', 'camera', 'camera_lidar', 'orbslam3', 'dpvo']
# Built into the image by orbslam3/install.sh and colcon (Dockerfile.robots).
ORBSLAM3_NODE = Path('/opt/orbslam3/ws/install/orbslam3_ros/lib/orbslam3_ros/rgbd_slam')
# DPVO and its network are installed into the image by dpvo/install.sh; the node runs from here.
DPVO_NETWORK = Path('/opt/dpvo/models/dpvo.pth')
DPVO_NODE = ROOT / 'dpvo' / 'dpvo_node.py'
CAMERA_TOPICS = [('rgb/image', '/camera/image'), ('depth/image', '/camera/depth_image'),
                 ('rgb/camera_info', '/camera/camera_info')]

RTABMAP = {  # rtabmap's own settings are strings
    'frame_id': 'base_link',
    'odom_frame_id': 'odom',        # odometry from TF: Gazebo's wheel odometry
    'map_frame_id': 'map',
    'subscribe_rgb': True,
    'subscribe_depth': True,
    'wait_for_transform': 0.2,
    'use_sim_time': True,
    'Reg/Force3DoF': 'true',        # ground robots: x, y, yaw only
    'Optimizer/GravitySigma': '0',  # no IMU in the graph: don't constrain roll and pitch
    'Rtabmap/DetectionRate': '2',   # update the map and map -> odom twice a second (default 1)
    'RGBD/LinearUpdate': '0.1',     # a new node every 10 cm or 0.1 rad
    'RGBD/AngularUpdate': '0.1',
    'Grid/3D': 'false',             # 2D occupancy grid for Nav2
    'Grid/RayTracing': 'true',      # clear free space between the sensor and obstacles
    'Grid/CellSize': '0.05',
    'Grid/MaxGroundHeight': '0.05', # below this: floor; above: obstacle (up to 2 m)
    'Grid/MaxObstacleHeight': '2.0',
    'Grid/NormalsSegmentation': 'false',  # split floor and obstacles by height only
}
CAMERA = {
    **RTABMAP,
    'approx_sync': False,           # Gazebo stamps the image, depth and info of a frame alike
    'Grid/Sensor': '1',             # obstacles from the depth image
    'Grid/RangeMax': '8.0',           # depth images reach 10 m
}
CAMERA_LIDAR = {
    **RTABMAP,
    'subscribe_scan': True,
    'approx_sync': True,            # scans and images come at different times
    'Grid/Sensor': '0',             # obstacles from the lidar
    'Grid/RangeMax': '20.0',
    'Reg/Strategy': '1',            # registration by the scans (ICP), from a visual guess
    'RGBD/NeighborLinkRefining': 'true',  # correct wheel odometry between nodes by ICP
    'Icp/MaxTranslation': '0.5',    # accept ICP corrections up to 0.5 m (default 0.2)
    'Icp/VoxelSize': '0.05',
    'Icp/MaxCorrespondenceDistance': '0.5',
    'Icp/PointToPlane': 'true',
}


def setup(context):
    method = LaunchConfiguration('method').perform(context)
    if method not in METHODS:
        raise RuntimeError(f"method:={method} not valid. Use one of: {', '.join(METHODS)}")
    actions = []
    if method == 'lidar':
        actions.append(IncludeLaunchDescription(
            PythonLaunchDescriptionSource(PathJoinSubstitution(
                [FindPackageShare('slam_toolbox'), 'launch', 'online_async_launch.py'])),
            launch_arguments={'slam_params_file': str(ROOT / 'config' / 'slam_toolbox.yaml'),
                              'use_sim_time': 'true'}.items()))
    elif method == 'orbslam3':
        if not ORBSLAM3_NODE.exists():
            raise RuntimeError(f'{ORBSLAM3_NODE} not found: rebuild the image (docker compose '
                               'build) and recreate the container (docker compose up -d)')
        actions.append(Node(
            executable=str(ORBSLAM3_NODE), name='orbslam3', namespace='slam',
            parameters=[{'use_sim_time': True}], remappings=CAMERA_TOPICS, output='screen'))
    elif method == 'dpvo':
        if not DPVO_NETWORK.exists():
            raise RuntimeError(f'{DPVO_NETWORK} not found: rebuild the image (docker compose '
                               'build) and recreate the container (docker compose up -d)')
        actions.append(Node(
            executable=str(DPVO_NODE), name='dpvo', namespace='slam',
            parameters=[{'use_sim_time': True}], remappings=CAMERA_TOPICS, output='screen'))
    else:
        actions.append(Node(
            package='rtabmap_slam', executable='rtabmap', namespace='slam',
            parameters=[CAMERA if method == 'camera' else CAMERA_LIDAR],
            remappings=[('rgb/image', '/camera/image'), ('depth/image', '/camera/depth_image'),
                        ('rgb/camera_info', '/camera/camera_info'), ('scan', '/scan'),
                        ('map', '/map')],
            arguments=['--delete_db_on_start'],  # a new map each run (~/.ros/rtabmap.db)
            output='screen'))
    if LaunchConfiguration('rviz').perform(context).lower() == 'true':
        actions.append(Node(
            package='rviz2', executable='rviz2',
            arguments=['-d', str(ROOT / 'config' / 'slam.rviz')],
            parameters=[{'use_sim_time': True}]))
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('method', default_value='lidar',
                              description=f"SLAM method: {', '.join(METHODS)}"),
        DeclareLaunchArgument('rviz', default_value='true', description='Show the map in RViz'),
        OpaqueFunction(function=setup),
    ])
