# ros2_general

Simple Gazebo simulation with ROS 2, in Docker: ROS 2 Jazzy + Gazebo Harmonic.

The world (`worlds/simple.sdf`) has a ground plane, a red box, and a two-wheeled robot
driven by `/cmd_vel`. A bridge (`config/bridge.yaml`) connects these topics between
Gazebo and ROS 2:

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
docker compose build   # first time only
./sim.sh               # Gazebo window + bridge
./teleop.sh            # in a second terminal: drive with the keyboard
```

`./sim.sh gz_args:=-s` runs without the Gazebo window (server only).

Shell inside the running container:

```bash
docker exec -it ros2_general_gazebo bash
ros2 topic echo /odom
ros2 topic pub -r 10 /cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.5}, angular: {z: 0.3}}"
```

Stop: `docker compose down`.

## Layout

```
Dockerfile           osrf/ros:jazzy-desktop + ros_gz + teleop_twist_keyboard
docker-compose.yml   host network, X11, NVIDIA; mounts this repo at /ros2_general
launch/sim.launch.py starts gz sim (via ros_gz_sim) and the parameter_bridge
worlds/simple.sdf    the world and robot
config/bridge.yaml   ROS <-> Gazebo topic mapping
```

The repo is mounted into the container, so edits to the world, bridge or launch file
apply on the next `./sim.sh` without rebuilding.
