cmake_minimum_required(VERSION 3.0.2)
project(upros_lidar_filter)

set(CMAKE_CXX_STANDARD 11)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(catkin REQUIRED COMPONENTS
  roscpp
  sensor_msgs
)

catkin_package(CATKIN_DEPENDS roscpp sensor_msgs)

include_directories(
  include 
  ${catkin_INCLUDE_DIRS}
)

add_executable(blob_lidar_filter src/blob_lidar_filter.cpp)
target_link_libraries(blob_lidar_filter
   ${catkin_LIBRARIES}
)
