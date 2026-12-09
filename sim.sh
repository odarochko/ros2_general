#!/usr/bin/env bash
# Start Gazebo with worlds/simple.sdf and the ROS 2 bridge.
# Usage: ./sim.sh [extra launch args...]
# Examples:
#   ./sim.sh
#   ./sim.sh gz_args:=-s                          # no Gazebo GUI (server only)
#   ./sim.sh world:=/ros2_general/worlds/other.sdf
set -e
cd "$(dirname "$0")"

xhost +local:docker >/dev/null 2>&1 || true
docker compose up -d

docker exec -it ros2_general_gazebo bash -c "source /opt/ros/jazzy/setup.bash && \
  ros2 launch launch/sim.launch.py $*"
