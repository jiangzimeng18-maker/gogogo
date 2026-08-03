cmake_minimum_required(VERSION 3.0.2)
project(restaurant_3d_clean)

set(CMAKE_CXX_STANDARD 11)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

set(CMAKE_THREAD_PREFER_PTHREAD TRUE)
set(THREADS_PREFER_PTHREAD_FLAG TRUE)
find_package(Threads REQUIRED)

find_package(catkin REQUIRED COMPONENTS
  actionlib
  apriltag_ros
  dynamic_reconfigure
  geometry_msgs
  message_filters
  move_base_msgs
  nav_msgs
  roscpp
  rosgraph_msgs
  rospy
  sensor_msgs
  std_msgs
  std_srvs
  tf2
  tf2_geometry_msgs
  tf2_ros
  upros_message
  visualization_msgs
)

catkin_package(
  INCLUDE_DIRS include
  CATKIN_DEPENDS
    actionlib
    apriltag_ros
    dynamic_reconfigure
    geometry_msgs
    message_filters
    move_base_msgs
    nav_msgs
    roscpp
    rosgraph_msgs
    rospy
    sensor_msgs
    std_msgs
    std_srvs
    tf2
    tf2_geometry_msgs
    tf2_ros
    upros_message
    visualization_msgs
)

include_directories(include ${catkin_INCLUDE_DIRS})

add_executable(restaurant_2026_node src/restaurant_2026.cpp)
add_dependencies(restaurant_2026_node ${catkin_EXPORTED_TARGETS})
target_link_libraries(restaurant_2026_node ${catkin_LIBRARIES} ${CMAKE_THREAD_LIBS_INIT})

add_executable(restaurant_navigation_only_node src/restaurant_navigation_only.cpp)
add_dependencies(restaurant_navigation_only_node ${catkin_EXPORTED_TARGETS})
target_link_libraries(restaurant_navigation_only_node ${catkin_LIBRARIES})

catkin_install_python(PROGRAMS
  scripts/manual_arm_sequence.py
  scripts/restaurant_run_logger.py
  scripts/segment_test_logger.py
  scripts/restaurant_field_position_publisher.py
  scripts/restaurant_trajectory_image_recorder.py
  scripts/restaurant_route_marker_publisher.py
  scripts/restaurant_tag_rviz_publisher.py
  scripts/plot_restaurant_run.py
  scripts/plot_trajectory_on_map.py
  scripts/navigation_field_calibrator.py
  scripts/mapping_diagnostics_logger.py
  scripts/generate_manual_field_map.py
  scripts/restaurant_field_frame_aligner.py
  scripts/restaurant_field_frame_publisher.py
  scripts/field_asset_validator.py
  scripts/vision_guided_pick.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

install(FILES
  scripts/arm_sequence_common.py
  scripts/route_config.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

install(DIRECTORY include/${PROJECT_NAME}/
  DESTINATION ${CATKIN_PACKAGE_INCLUDE_DESTINATION}
)
