#!/usr/bin/env bash
# Start Gazebo with a world, a robot, and the ROS 2 bridge.
# Usage: ./sim.sh [robot] [world] [extra launch args...]
#   robot: simple_ugv (default), husky, jackal, turtlebot3 -- any robots/<name>.sdf
#   world: simple (default), hall, office, warehouse      -- any worlds/<name>.sdf
#   Robot and world names can come in either order.
# Examples:
#   ./sim.sh
#   ./sim.sh husky
#   ./sim.sh husky office
#   ./sim.sh warehouse                            # default robot
#   ./sim.sh jackal hall x:=-2 yaw:=1.57          # spawn pose
#   ./sim.sh turtlebot3 gz_args:=-s               # no Gazebo GUI (server only)
#   ./sim.sh world:=/ros2_general/worlds/other.sdf
set -e
cd "$(dirname "$0")"

names() { for f in "$1"/*.sdf; do basename "$f" .sdf; done; }

# Arguments without ":=" are robot or world names: "./sim.sh husky office" means
# "robot:=husky world:=office".
ARGS=()
for arg in "$@"; do
  if [[ "$arg" == *:=* ]]; then
    ARGS+=("$arg")
  elif [[ -f "robots/$arg.sdf" ]]; then
    ARGS+=("robot:=$arg")
  elif [[ -f "worlds/$arg.sdf" ]]; then
    ARGS+=("world:=$arg")
  else
    echo "Unknown robot or world '$arg'." >&2
    echo "  Robots: $(names robots | tr '\n' ' ')" >&2
    echo "  Worlds: $(names worlds | tr '\n' ' ')" >&2
    exit 1
  fi
done

xhost +local:docker >/dev/null 2>&1 || true
docker compose up -d

docker exec -it ros2_general_gazebo bash -c "source /opt/ros/jazzy/setup.bash && \
  ros2 launch launch/sim.launch.py ${ARGS[*]}"
