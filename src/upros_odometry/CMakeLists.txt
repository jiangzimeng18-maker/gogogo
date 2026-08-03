cmake_minimum_required(VERSION 3.0.2)
project(upros_odometry)

find_package(catkin REQUIRED COMPONENTS
  geometry_msgs
  nav_msgs
  rospy
)

catkin_package(CATKIN_DEPENDS geometry_msgs nav_msgs rospy)

catkin_install_python(
  PROGRAMS scripts/odom_ekf.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)
