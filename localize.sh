#!/usr/bin/env bash
# Localize the robot that ./sim.sh is running (in hall, office or warehouse: camera and lidar
# odometry need their features). Opens RViz and logs each mode's error against ground truth.
# Usage: ./localize.sh [modes] [extra launch args...]
#   modes: all (default), or comma-separated: camera, camera_imu, lidar, wheels, camera_wheels,
#          lidar_wheels, camera_lidar_wheels, camera_imu_lidar_wheels
# Examples:
#   ./localize.sh                         # every mode side by side
#   ./localize.sh lidar_wheels
#   ./localize.sh camera,camera_imu rviz:=false
set -e
cd "$(dirname "$0")"

MODES=all
if [[ $# -gt 0 && "$1" != *:=* ]]; then
  MODES=$1
  shift
fi

xhost +local:docker >/dev/null 2>&1 || true
docker exec -it ros2_general_gazebo bash -c "source /opt/ros/jazzy/setup.bash && \
  ros2 launch launch/localization.launch.py modes:=$MODES $*"
