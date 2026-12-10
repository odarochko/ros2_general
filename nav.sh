#!/usr/bin/env bash
# Navigate the robot ./sim.sh is running with Nav2: in RViz, "2D Pose Estimate" if the robot is
# not at its spawn pose, then "Nav2 Goal" to send it somewhere.
# Usage: ./nav.sh [map] [extra launch args...]
#   map: a map saved with ./slam.sh save, maps/<map>.yaml (default: the running world's map,
#        e.g. maps/hall.yaml), or slam to map while navigating (slam_method:=camera_lidar etc.)
# Examples:
#   ./nav.sh                       # the world's saved map, localized with AMCL
#   ./nav.sh slam                  # no map yet: lidar SLAM builds it as the robot goes
#   ./nav.sh hall x:=2 yaw:=1.57   # initial pose on the map (default: the origin)
set -e
cd "$(dirname "$0")"

ARGS=()
for arg in "$@"; do
  if [[ "$arg" == *:=* ]]; then
    ARGS+=("$arg")
  else
    ARGS+=("map:=$arg")
  fi
done

xhost +local:docker >/dev/null 2>&1 || true
docker exec -it ros2_general_gazebo bash -c "source /opt/ros/jazzy/setup.bash && \
  ros2 launch launch/nav2.launch.py ${ARGS[*]}"
