#!/usr/bin/env bash
# Map the world ./sim.sh is running (hall, office or warehouse: SLAM needs features), then save
# the map for Nav2. Drive around with ./teleop.sh while it maps.
# Usage: ./slam.sh [method] [extra launch args...]
#        ./slam.sh save [name]     # writes maps/<name>.yaml and .pgm (default name: the world's)
#   method: lidar (default, slam_toolbox), camera (rtabmap, RGB-D camera),
#           camera_lidar (rtabmap, RGB-D camera and lidar)
#           orbslam3 (ORB-SLAM3, RGB-D camera; no map to save, the pose only)
#           dpvo (DPVO, camera, scaled by depth; GPU; no map to save, the pose only)
# Examples:
#   ./slam.sh
#   ./slam.sh camera_lidar rviz:=false
#   ./slam.sh save                 # maps/hall.yaml when the world is hall
set -e
cd "$(dirname "$0")"

if [[ "$1" == save ]]; then
  NAME=$2
  if [[ -z "$NAME" ]]; then  # the running world's name, from its Gazebo services (/world/<name>/...)
    NAME=$(docker exec ros2_general_gazebo bash -c "source /opt/ros/jazzy/setup.bash && gz service -l" \
           | sed -n 's#^/world/\([^/]*\)/.*#\1#p' | head -1)
    NAME=${NAME:-map}
  fi
  docker exec ros2_general_gazebo bash -c "source /opt/ros/jazzy/setup.bash && mkdir -p maps && \
    ros2 run nav2_map_server map_saver_cli -f maps/$NAME --ros-args -p use_sim_time:=true && \
    chown $(id -u):$(id -g) maps maps/$NAME.yaml maps/$NAME.pgm"
  exit
fi

METHOD=lidar
if [[ $# -gt 0 && "$1" != *:=* ]]; then
  METHOD=$1
  shift
fi

xhost +local:docker >/dev/null 2>&1 || true
docker exec -it ros2_general_gazebo bash -c "source /opt/ros/jazzy/setup.bash && \
  ros2 launch launch/slam.launch.py method:=$METHOD $*"
