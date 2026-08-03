cmake_minimum_required(VERSION 3.0.2)
project(upros_arm)

set(CMAKE_CXX_STANDARD 11)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(catkin REQUIRED COMPONENTS
  roscpp
  std_msgs
  std_srvs
  upros_message
)

catkin_package(
  CATKIN_DEPENDS roscpp std_msgs std_srvs upros_message
)

include_directories(include ${catkin_INCLUDE_DIRS})

add_executable(upros_arm_control
  src/control_center.cpp
)
target_link_libraries(upros_arm_control ${catkin_LIBRARIES})
add_dependencies(upros_arm_control ${${PROJECT_NAME}_EXPORTED_TARGETS} ${catkin_EXPORTED_TARGETS})
