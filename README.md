# ros2_general

Simple Gazebo simulation with ROS 2, in Docker: ROS 2 Jazzy + Gazebo Harmonic.

The world (`worlds/simple.sdf`) has a ground plane and a red box. The launch file spawns a
robot into it, picked with `robot:=` (see [Robots](#robots)). Every robot is driven by
`/cmd_vel`, and a bridge (`config/bridge.yaml`) connects these topics between Gazebo and ROS 2:

| ROS topic  | Type                      | Direction    |
|------------|---------------------------|--------------|
| `/cmd_vel` | `geometry_msgs/msg/Twist` | ROS → Gazebo |
| `/odom`    | `nav_msgs/msg/Odometry`   | Gazebo → ROS |
| `/tf`      | `tf2_msgs/msg/TFMessage`  | Gazebo → ROS |
| `/clock`   | `rosgraph_msgs/msg/Clock` | Gazebo → ROS |

## Requirements

Docker with Compose, an X11 desktop, and the NVIDIA Container Toolkit (`runtime: nvidia`
in `docker-compose.yml`). Without an NVIDIA GPU, delete the `runtime: nvidia` line and the
`NVIDIA_*` / `__NV_*` / `__GLX_*` variables.

## Run

```bash
docker build -t ros2-general-gazebo:jazzy .   # base image, first time only
docker compose build                          # robots image on top of it (Dockerfile.robots)
./sim.sh                                      # Gazebo window + bridge, default robot
./teleop.sh                                   # in a second terminal: drive with the keyboard
```

Pick the robot by name as the first argument; anything after it is passed to the launch file:

```bash
./sim.sh husky                    # or simple_ugv, jackal, turtlebot3 (see Robots below)
./sim.sh jackal x:=-3 yaw:=1.57   # spawn pose (x, y, z in m, yaw in rad)
./sim.sh gz_args:=-s              # default robot, no Gazebo window (server only)
```

Shell inside the running container:

```bash
docker exec -it ros2_general_gazebo bash
ros2 topic echo /odom
ros2 topic pub -r 10 /cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.5}, angular: {z: 0.3}}"
```

Stop: `docker compose down`.

## Robots

| `./sim.sh <robot>`     | Robot                                             | Model from                    | TF                       |
|------------------------|---------------------------------------------------|-------------------------------|--------------------------|
| `simple_ugv` (default) | 2-wheel diff drive with a caster, 2 m long box    | `robots/simple_ugv.sdf`       | `odom -> chassis`        |
| `husky`                | Clearpath Husky, 4-wheel skid steer, ~1 m         | Gazebo Fuel (COSTAR Husky)    | `odom -> base_link`      |
| `jackal`               | Clearpath Jackal-sized, 4-wheel skid steer, 0.5 m | Gazebo Fuel (SubT X2)         | `odom -> base_link`      |
| `turtlebot3`           | TurtleBot3 Burger, 2-wheel diff drive, 0.14 m     | `ros-jazzy-turtlebot3-gazebo` | `odom -> base_footprint` |

Each robot is one file, `robots/<name>.sdf`: a model whose origin is on the ground, with a
DiffDrive plugin on `/cmd_vel`, `/odom` and `/tf`, so the bridge and teleop work unchanged.
The Fuel models are downloaded the first time they are used (internet needed, a few seconds)
and kept in the `gz_fuel_cache` Docker volume. The sensors that come with the Husky, Jackal and
TurtleBot3 models (cameras, lidars, IMU) are inactive: the world does not load the Sensors system.

To add a robot, copy `robots/husky.sdf` to `robots/<name>.sdf`, point the `<include>` URI at
another model (a Fuel URL or `model://...`), and set the wheel joints, wheel separation and
radius, and the include's height so the wheels touch z=0. `robot:=` also accepts a path to any
model SDF file that drives itself from `/cmd_vel`.

## Layout

```
Dockerfile           base image: osrf/ros:jazzy-desktop + ros_gz + teleop_twist_keyboard
Dockerfile.robots    extends the base image with robot models (TurtleBot3)
docker-compose.yml   host network, X11, NVIDIA; mounts this repo at /ros2_general
launch/sim.launch.py starts gz sim (via ros_gz_sim), spawns the robot, starts the parameter_bridge
worlds/simple.sdf    the world: ground and a box
robots/*.sdf         the robots robot:= can pick
config/bridge.yaml   ROS <-> Gazebo topic mapping
```

The repo is mounted into the container, so edits to the world, robots, bridge or launch file
apply on the next `./sim.sh` without rebuilding.
