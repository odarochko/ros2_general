# ros2_general

Simple Gazebo simulation with ROS 2, in Docker: ROS 2 Jazzy + Gazebo Harmonic.

The launch file spawns a robot (see [Robots](#robots)) into a world (see [Worlds](#worlds)).
Every robot is driven by `/cmd_vel` and carries the same sensor kit, and a bridge
(`config/bridge.yaml`) connects these topics between Gazebo and ROS 2. On top of that:
[localization](#localization) in eight sensor combinations, [SLAM](#slam) with slam_toolbox and
rtabmap, and navigation with Nav2.

| ROS topic              | Type                         | Direction    |
|------------------------|------------------------------|--------------|
| `/cmd_vel`             | `geometry_msgs/msg/Twist`    | ROS → Gazebo |
| `/odom`                | `nav_msgs/msg/Odometry`      | Gazebo → ROS |
| `/tf`                  | `tf2_msgs/msg/TFMessage`     | Gazebo → ROS |
| `/clock`               | `rosgraph_msgs/msg/Clock`    | Gazebo → ROS |
| `/imu`                 | `sensor_msgs/msg/Imu`        | Gazebo → ROS |
| `/scan`                | `sensor_msgs/msg/LaserScan`  | Gazebo → ROS |
| `/camera/image`        | `sensor_msgs/msg/Image`      | Gazebo → ROS |
| `/camera/depth_image`  | `sensor_msgs/msg/Image`      | Gazebo → ROS |
| `/camera/camera_info`  | `sensor_msgs/msg/CameraInfo` | Gazebo → ROS |
| `/ground_truth/odom`   | `nav_msgs/msg/Odometry`      | Gazebo → ROS |

The sensor and ground-truth topics are bridged lazily: Gazebo renders the camera and lidar only
while a ROS node subscribes to them.

## Requirements

Docker with Compose, an X11 desktop, and the NVIDIA Container Toolkit (`runtime: nvidia`
in `docker-compose.yml`). Without an NVIDIA GPU, delete the `runtime: nvidia` line and the
`NVIDIA_*` / `__NV_*` / `__GLX_*` variables.

## Run

```bash
docker build -t ros2-general-gazebo:jazzy .   # base image, first time only
docker compose build                          # robots, localization, SLAM, Nav2 on top (Dockerfile.robots)
./sim.sh                                      # Gazebo window + bridge, default robot
./teleop.sh                                   # in a second terminal: drive with the keyboard
```

Pick the robot and the world by name, in either order; `name:=value` arguments are passed to
the launch file:

```bash
./sim.sh husky                    # or simple_ugv, jackal, turtlebot3 (see Robots below)
./sim.sh husky hall               # or simple, office, warehouse (see Worlds below)
./sim.sh office                   # default robot
./sim.sh jackal hall x:=-3 yaw:=1.57   # spawn pose (x, y, z in m, yaw in rad)
./sim.sh gz_args:=-s              # default robot and world, no Gazebo window (server only)
```

Shell inside the running container:

```bash
docker exec -it ros2_general_gazebo bash
ros2 topic echo /odom
ros2 topic pub -r 10 /cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.5}, angular: {z: 0.3}}"
```

Stop: `docker compose down`.

## Robots

| `./sim.sh <robot>`     | Robot                                             | Model from                    | Base frame       |
|------------------------|---------------------------------------------------|-------------------------------|------------------|
| `simple_ugv` (default) | 2-wheel diff drive with a caster, 2 m long box    | `robots/simple_ugv.sdf`       | `base_link`      |
| `husky`                | Clearpath Husky, 4-wheel skid steer, ~1 m         | Gazebo Fuel (COSTAR Husky)    | `base_link`      |
| `jackal`               | Clearpath Jackal-sized, 4-wheel skid steer, 0.5 m | Gazebo Fuel (SubT X2)         | `base_link`      |
| `turtlebot3`           | TurtleBot3 Burger, 2-wheel diff drive, 0.14 m     | `ros-jazzy-turtlebot3-gazebo` | `base_footprint` |

Each robot is one file, `robots/<name>.sdf`: a model whose origin is on the ground, with a
DiffDrive plugin on `/cmd_vel`, `/odom` and `/tf` (TF `odom -> <base frame>`), so the bridge and
teleop work unchanged. The Fuel models are downloaded the first time they are used (internet
needed, a few seconds) and kept in the `gz_fuel_cache` Docker volume.

Every robot also carries the sensor kit in `models/sensor_kit`: an RGB-D camera (640x480, 15 Hz),
a 360° 2D lidar (720 rays, 10 Hz, 25 m) and an IMU (100 Hz), mounted where their view is clear
of the robot's own body. The robot file gives the kit's pose; `launch/sim.launch.py` reads it and
publishes the sensor frames on `/tf_static` (`base_link -> sensor_mount -> camera_link,
camera_optical_frame, lidar_link, imu_link`; TurtleBot3's `base_footprint` is also published as
`base_link`). An OdometryPublisher gives the robot's true pose on `/ground_truth/odom`. The
models' own sensors (Husky, Jackal, TurtleBot3) are not bridged.

To add a robot, copy `robots/husky.sdf` to `robots/<name>.sdf`, point the first `<include>` URI at
another model (a Fuel URL or `model://...`), and set the wheel joints, wheel separation and
radius, the include's height so the wheels touch z=0, and the sensor kit's pose. `robot:=` also
accepts a path to any model SDF file that drives itself from `/cmd_vel`.

## Worlds

| `./sim.sh <world>` | World                                                                |
|--------------------|----------------------------------------------------------------------|
| `simple` (default) | ground plane and a red box                                           |
| `hall`             | 20 x 14 m hall: crates, pillars and barrels around a clear middle    |
| `office`           | 16 x 12 m: a 3 m corridor with five rooms off it through 2 m doorways |
| `warehouse`        | 24 x 16 m: four rows of 2.2 m shelves with 3 m aisles; repetitive    |

`hall`, `office` and `warehouse` are generated by `models/generate.py` (layouts there; re-run it
after editing): every surface is textured with random shapes so camera odometry finds features,
and every obstacle is at least 1.1 m tall so the 2D lidar sees it. In the hall and the office
every object has its own texture; the warehouse's shelves share one, which makes it repetitive. Robots spawn at the origin,
which each layout keeps clear; `scripts/drive_tour.py` drives a fixed tour of each world.
`world:=` also accepts a path to any world file that loads the Sensors and Imu systems.

## Localization

Estimates the robot's motion from its sensors with ROS 2 tools, in any of these modes, several
at once if you like:

| Mode                      | Sensors fused                                 |
|---------------------------|-----------------------------------------------|
| `camera`                  | RGB-D camera                                  |
| `camera_imu`              | RGB-D camera + IMU gyro                       |
| `lidar`                   | 2D lidar                                      |
| `wheels`                  | wheel odometry                                |
| `camera_wheels`           | RGB-D camera + wheel odometry                 |
| `lidar_wheels`            | 2D lidar + wheel odometry                     |
| `camera_lidar_wheels`     | RGB-D camera + 2D lidar + wheel odometry      |
| `camera_imu_lidar_wheels` | RGB-D camera + IMU + 2D lidar + wheel odometry |

```bash
./sim.sh husky hall               # a world with features for the camera and lidar
./localize.sh                     # second terminal: every mode at once, RViz, error log
./localize.sh lidar_wheels        # one mode
./localize.sh camera,camera_imu rviz:=false
./teleop.sh                       # third terminal: drive around
```

How it works (`launch/localization.launch.py`):

- `camera`: rtabmap's `rgbd_odometry` (visual odometry) → `/localization/source/camera`
- `lidar`: rtabmap's `icp_odometry` (2D scan matching) → `/localization/source/lidar`
- `wheels`: Gazebo's `/odom`, given a covariance by `scripts/wheel_odom_covariance.py` (Gazebo
  leaves it at zero, which the EKF would treat as a perfect sensor) → `/localization/source/wheels`
- `imu`: the gyro's turn rate from `/imu`

Each source runs once, shared by every mode that uses it. Each mode is a robot_localization EKF
(2D) that fuses the velocities of its sources into `/localization/<mode>/odom`, starting at zero
where the robot was when localization started. A mode is just its sensors joined by `_`, so any
other combination works too (e.g. `lidar_imu`).

`scripts/localization_eval.py` compares every mode with `/ground_truth/odom` and logs the position
and heading error every 5 s; it also publishes each mode's path, which RViz
(`config/localization.rviz`) draws against the true path. The estimates are topics only: the
`odom -> base` TF stays Gazebo's wheel odometry.

Errors after driving a closed 3 x 2 m rectangle (10 m) in the hall, one run each:

| Mode                      | simple_ugv | husky | jackal | turtlebot3 |
|---------------------------|-----------:|------:|-------:|-----------:|
| `camera`                  | 0.05 m | 0.08 m | 0.03 m | 0.02 m |
| `camera_imu`              | 0.09 m | 0.02 m | 0.02 m | 0.00 m |
| `lidar`                   | 0.01 m | 0.01 m | 0.02 m | 0.01 m |
| `wheels`                  | 0.51 m | 0.22 m | 0.39 m | 0.91 m |
| `camera_wheels`           | 0.01 m | 0.11 m | 0.06 m | 0.14 m |
| `lidar_wheels`            | 0.03 m | 0.02 m | 0.03 m | 0.07 m |
| `camera_lidar_wheels`     | 0.02 m | 0.05 m | 0.04 m | 0.05 m |
| `camera_imu_lidar_wheels` | 0.06 m | 0.03 m | 0.03 m | 0.04 m |

Wheel odometry drifts most, because it cannot see wheel slip: the skid-steer Husky and Jackal
slip whenever they turn, and TurtleBot3 turns about 10% less than its odometry says at 0.5 rad/s.
Camera and lidar odometry correct that, and the IMU's gyro steadies the heading. Results vary a
few centimetres from run to run. The `simple` world has almost nothing for the camera or lidar
to track: use `hall`.

## SLAM

Builds a 2D occupancy map while the robot drives, and keeps the robot located in it: the
`map -> odom` TF, which corrects the wheel odometry's drift.

| Method              | Tool                         | Sensors                                   |
|---------------------|------------------------------|-------------------------------------------|
| `lidar` (default)   | slam_toolbox (online async)  | 2D lidar + wheel odometry                 |
| `camera`            | rtabmap                      | RGB-D camera + wheel odometry             |
| `camera_lidar`      | rtabmap                      | RGB-D camera + 2D lidar + wheel odometry  |
| `orbslam3`          | ORB-SLAM3 (RGB-D)            | RGB-D camera; no map, the pose only       |
| `dpvo`              | DPVO (learned, GPU)          | camera, depth for scale; no map           |

```bash
./sim.sh husky hall               # a world with features: hall, office or warehouse
./slam.sh                         # second terminal: lidar SLAM and RViz
./slam.sh camera_lidar            # or another method
./teleop.sh                       # third terminal: drive until the map is complete
./slam.sh save                    # maps/<world>.yaml and .pgm, for Nav2 (or: ./slam.sh save <name>)
```

How it works (`launch/slam.launch.py`):

- `lidar`: slam_toolbox matches each scan against the map built so far and closes loops when
  it comes back to a known place (`config/slam_toolbox.yaml`).
- `camera`: rtabmap adds a node with the camera image and depth every 10 cm or 0.1 rad, finds
  loop closures by visual words, and projects the depth image into the 2D map (up to 8 m).
- `camera_lidar`: rtabmap as above, but every step of the wheel odometry is corrected by ICP on
  the scans, loop closures are checked with the scans too, and the map comes from the lidar.
- `orbslam3`: ORB-SLAM3 tracks ORB features in every camera image by itself, keeps a sparse map
  of them and closes loops by visual words (`orbslam3/orbslam3_ros`, a ROS 2 node around it). It
  builds no occupancy grid, so there is nothing to `./slam.sh save` for Nav2. It is compiled from
  source into the image (`orbslam3/install.sh`), which adds about 5 minutes to the first
  `docker compose build`.
- `dpvo`: [DPVO](https://github.com/princeton-vl/DPVO) follows small image patches with a trained
  network and bundle adjustment on the GPU. It is monocular, so its trajectory has no scale (and
  the scale drifts), and it starts poorly: only once the image moves enough, often on a turn,
  which shows little depth. `dpvo/dpvo_node.py` therefore leaves the robot on wheel odometry until
  DPVO has run 15 keyframes, anchors DPVO there at the pose odometry gave, and from then on scales
  each step between DPVO's keyframes to metres by the depth image (the median ratio of measured to
  DPVO's depth over the keyframes' patches). DPVO sometimes loses its heading on a turn on the
  spot, so the node checks it against the wheel odometry over the last 2 s and, if they disagree,
  restarts it and goes on with odometry meanwhile. It tracks every 2nd image: DPVO is trained on
  more motion between images than a slow robot at 15 Hz gives. DPV-SLAM's loop closure is off
  (the node's `loop_closure` parameter): here it moved the pose more than it corrected. On the
  hall tour (Husky, replayed offline) most runs stay within 4 to 6 cm on average, but about one in
  four drifts to 0.5 to 1 m; DPVO's results vary from run to run. Like ORB-SLAM3 it builds no
  occupancy grid. It needs an NVIDIA GPU; `dpvo/install.sh` puts PyTorch
  with CUDA, DPVO and its network into the image (about 6 GB), for the GPU in `DPVO_CUDA_ARCH`
  (8.9, RTX 40xx, by default: `docker compose build --build-arg DPVO_CUDA_ARCH=8.6` for an
  RTX 30xx).

slam_toolbox and rtabmap take the motion between updates from the wheel odometry
(`odom -> base_link`) and publish `/map`; all five publish `map -> odom`. rtabmap's database is `~/.ros/rtabmap.db`, started afresh each
run. Lidar SLAM is the most accurate and robust here; camera-only SLAM depends on the wheel
odometry between its 2 Hz updates and struggles on TurtleBot3, whose camera sits 0.24 m above the
floor and slips on turns.

## Layout

```
Dockerfile                    base image: osrf/ros:jazzy-desktop + ros_gz + teleop_twist_keyboard
Dockerfile.robots             extends it: TurtleBot3, robot_localization, rtabmap, slam_toolbox, Nav2,
                              ORB-SLAM3, DPVO
docker-compose.yml            host network, X11, NVIDIA; mounts this repo at /ros2_general
launch/sim.launch.py          gz sim (via ros_gz_sim), the robot, its sensor frames, the bridge
launch/localization.launch.py localization modes (see Localization)
launch/slam.launch.py         SLAM methods (see SLAM)
orbslam3/                     ORB-SLAM3: build script and its ROS 2 node
dpvo/                         DPVO: install script and its ROS 2 node
worlds/*.sdf                  simple, hall, office, warehouse (see Worlds)
robots/*.sdf                  the robots robot:= can pick
models/sensor_kit             camera, lidar and IMU shared by the robots
models/<world>                hall, office, warehouse: made by models/generate.py (edit, re-run it)
scripts/                      wheel odometry covariance, localization scoring, test tours, pictures
config/bridge.yaml            ROS <-> Gazebo topic mapping
config/localization.rviz      RViz: estimated paths against ground truth
config/slam_toolbox.yaml      slam_toolbox settings
config/slam.rviz              RViz: the map as it is built
maps/                         maps saved with ./slam.sh save
```

The repo is mounted into the container, so edits to the worlds, robots, bridge, launch files or
scripts apply on the next `./sim.sh` without rebuilding.
