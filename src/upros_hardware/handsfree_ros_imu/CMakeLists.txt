cmake_minimum_required(VERSION 3.0.2)
project(handsfree_ros_imu)

set(CMAKE_CXX_STANDARD 11)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(catkin REQUIRED COMPONENTS
  geometry_msgs
  roscpp
  rospy
  sensor_msgs
  std_srvs
  tf
)

catkin_package(
  CATKIN_DEPENDS geometry_msgs roscpp rospy sensor_msgs std_srvs tf
)

include_directories(include ${catkin_INCLUDE_DIRS})

add_executable(imu_calibrate
  src/imu_calibrate.cpp
  src/imu_calibrate_node.cpp
)
target_link_libraries(imu_calibrate ${catkin_LIBRARIES})

catkin_install_python(
  PROGRAMS scripts/hfi_b9_ros.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)
