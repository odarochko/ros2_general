FROM osrf/ros:jazzy-desktop

SHELL ["/bin/bash", "-c"]

# ros_gz pulls in Gazebo Harmonic (the Gazebo release paired with Jazzy)
# plus the ROS <-> Gazebo bridge and the ros_gz_sim launch files.
RUN apt-get update && \
    apt-get install -y --no-install-recommends \
      ros-jazzy-ros-gz \
      ros-jazzy-teleop-twist-keyboard && \
    rm -rf /var/lib/apt/lists/*

RUN echo "source /opt/ros/jazzy/setup.bash" >> /root/.bashrc

WORKDIR /ros2_general
