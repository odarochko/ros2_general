cmake_minimum_required(VERSION 3.16)
project(orbslam3_ros)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_BUILD_TYPE Release)
set(ORB_SLAM3_PREFIX /opt/orbslam3 CACHE PATH "Where orbslam3/install.sh installed ORB-SLAM3")
set(ORB_SLAM3_ROOT ${ORB_SLAM3_PREFIX}/ORB_SLAM3)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(message_filters REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(OpenCV 4 REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(Pangolin REQUIRED PATHS ${ORB_SLAM3_PREFIX} NO_DEFAULT_PATH)

add_executable(rgbd_slam src/rgbd_slam.cpp)
target_include_directories(rgbd_slam PRIVATE
  ${ORB_SLAM3_ROOT} ${ORB_SLAM3_ROOT}/include ${ORB_SLAM3_ROOT}/include/CameraModels
  ${ORB_SLAM3_ROOT}/Thirdparty/Sophus ${EIGEN3_INCLUDE_DIR})
target_link_libraries(rgbd_slam
  ${ORB_SLAM3_ROOT}/lib/libORB_SLAM3.so
  ${ORB_SLAM3_ROOT}/Thirdparty/DBoW2/lib/libDBoW2.so
  ${ORB_SLAM3_ROOT}/Thirdparty/g2o/lib/libg2o.so
  ${OpenCV_LIBS} ${Pangolin_LIBRARIES})
ament_target_dependencies(rgbd_slam
  rclcpp sensor_msgs geometry_msgs message_filters cv_bridge tf2 tf2_ros)
set_target_properties(rgbd_slam PROPERTIES INSTALL_RPATH
  "${ORB_SLAM3_ROOT}/lib;${ORB_SLAM3_ROOT}/Thirdparty/DBoW2/lib;${ORB_SLAM3_ROOT}/Thirdparty/g2o/lib;${ORB_SLAM3_PREFIX}/lib")

install(TARGETS rgbd_slam DESTINATION lib/${PROJECT_NAME})
ament_package()
