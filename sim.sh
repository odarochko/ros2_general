#!/usr/bin/env bash
# Start Gazebo with worlds/simple.sdf, a robot, and the ROS 2 bridge.
# Usage: ./sim.sh [robot] [extra launch args...]
#   robot: simple_ugv (default), husky, jackal, turtlebot3 -- any robots/<name>.sdf
# Examples:
#   ./sim.sh
#   ./sim.sh husky
#   ./sim.sh jackal x:=-2 yaw:=1.57               # spawn pose
#   ./sim.sh turtlebot3 gz_args:=-s               # no Gazebo GUI (server only)
#   ./sim.sh world:=/ros2_general/worlds/other.sdf
set -e
cd "$(dirname "$0")"

# A first argument without ":=" is a robot name: "./sim.sh husky" means "robot:=husky".
if [[ $# -gt 0 && "$1" != *:=* ]]; then
  if [[ ! -f "robots/$1.sdf" ]]; then
    echo "Unknown robot '$1'. Available:" $(for f in robots/*.sdf; do basename "$f" .sdf; done) >&2
    exit 1
  fi
  set -- "robot:=$1" "${@:2}"
fi

xhost +local:docker >/dev/null 2>&1 || true
docker compose up -d

docker exec -it ros2_general_gazebo bash -c "source /opt/ros/jazzy/setup.bash && \
  ros2 launch launch/sim.launch.py $*"
