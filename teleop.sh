#!/usr/bin/env bash
# Drive the robot from the keyboard (run while ./sim.sh is running).
set -e
docker exec -it ros2_general_gazebo bash -c "source /opt/ros/jazzy/setup.bash && \
  ros2 run teleop_twist_keyboard teleop_twist_keyboard"
