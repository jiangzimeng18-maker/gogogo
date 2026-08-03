cmake_minimum_required(VERSION 3.0.2)
project(bluesea2)

find_package(catkin REQUIRED COMPONENTS
  message_generation
  roscpp
  sensor_msgs
  std_msgs
  std_srvs
)

add_service_files(
  FILES
    Control.srv
    DefenceZone.srv
)
generate_messages()

catkin_package(
  CATKIN_DEPENDS message_runtime roscpp sensor_msgs std_msgs std_srvs
)

include_directories(${catkin_INCLUDE_DIRS})

add_executable(bluesea2_node
  src/bluesea_node.cpp
  src/uart_reader.cpp
  src/udp_reader.cpp
  src/tcp_reader.cpp
  src/parser.cpp
  src/uart.c
  src/data_process.cpp
  src/algorithmAPI.cpp
)
add_dependencies(bluesea2_node ${PROJECT_NAME}_generate_messages_cpp ${catkin_EXPORTED_TARGETS})
target_link_libraries(bluesea2_node ${catkin_LIBRARIES})

install(TARGETS bluesea2_node
  RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)
