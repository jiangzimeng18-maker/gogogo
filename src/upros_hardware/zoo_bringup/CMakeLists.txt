cmake_minimum_required(VERSION 3.0.2)
project(zoo_bringup)

set(CMAKE_CXX_STANDARD 11)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(catkin REQUIRED COMPONENTS
  geometry_msgs
  nav_msgs
  roscpp
  sensor_msgs
  std_msgs
  tf
  upros_message
)
find_package(Boost REQUIRED COMPONENTS system thread)

catkin_package(
  CATKIN_DEPENDS geometry_msgs nav_msgs roscpp sensor_msgs std_msgs tf upros_message
)

include_directories(
  include
  include/zoo_bringup
  ${catkin_INCLUDE_DIRS}
  ${Boost_INCLUDE_DIRS}
)

add_executable(zoo_driver
  src/main.cpp
  src/base_driver_config.cpp
  src/base_driver.cpp
  src/simple_dataframe_master.cpp
  src/serial_transport.cpp
)
add_dependencies(zoo_driver ${catkin_EXPORTED_TARGETS})
target_link_libraries(zoo_driver
  ${catkin_LIBRARIES}
  ${Boost_LIBRARIES}
)
