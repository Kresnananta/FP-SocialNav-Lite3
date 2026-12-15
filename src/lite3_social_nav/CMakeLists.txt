cmake_minimum_required(VERSION 3.0.2)
project(lite3_social_nav)

add_compile_options(-std=c++14)

find_package(catkin REQUIRED COMPONENTS
  costmap_2d
  cv_bridge
  dynamic_reconfigure
  geometry_msgs
  message_generation
  nav_msgs
  pluginlib
  roscpp
  rospy
  sensor_msgs
  std_msgs
  tf2
  tf2_geometry_msgs
  tf2_ros
  visualization_msgs
)

catkin_python_setup()

add_message_files(
  FILES
  TrackedPerson.msg
  TrackedPersons.msg
)

generate_messages(
  DEPENDENCIES
  std_msgs
  geometry_msgs
)

generate_dynamic_reconfigure_options(
  cfg/AsymmetricSocialLayer.cfg
)

catkin_package(
  INCLUDE_DIRS include
  LIBRARIES asymmetric_social_layer
  CATKIN_DEPENDS
    costmap_2d
    dynamic_reconfigure
    geometry_msgs
    message_runtime
    nav_msgs
    pluginlib
    roscpp
    rospy
    sensor_msgs
    std_msgs
    tf2
    tf2_geometry_msgs
    tf2_ros
    visualization_msgs
)

include_directories(
  include
  ${catkin_INCLUDE_DIRS}
)

add_library(asymmetric_social_layer
  src/asymmetric_social_layer.cpp
)

add_dependencies(asymmetric_social_layer
  ${${PROJECT_NAME}_EXPORTED_TARGETS}
  ${catkin_EXPORTED_TARGETS}
)

target_link_libraries(asymmetric_social_layer
  ${catkin_LIBRARIES}
)

install(TARGETS asymmetric_social_layer
  ARCHIVE DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
  LIBRARY DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
  RUNTIME DESTINATION ${CATKIN_GLOBAL_BIN_DESTINATION}
)

install(DIRECTORY include/${PROJECT_NAME}/
  DESTINATION ${CATKIN_PACKAGE_INCLUDE_DESTINATION}
)

install(FILES costmap_plugins.xml
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}
)

catkin_install_python(PROGRAMS
  scripts/leg_odom_tf_broadcaster.py
  scripts/human_detector_2d_node.py
  scripts/human_tracker_node.py
  scripts/sfm_velocity_modifier.py
  scripts/cmd_vel_safety_filter.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

install(DIRECTORY config launch rviz
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}
)

if(CATKIN_ENABLE_TESTING)
  catkin_add_gtest(test_asymmetric_social_layer
    test/test_asymmetric_social_layer.cpp
  )
  target_link_libraries(test_asymmetric_social_layer
    asymmetric_social_layer
    ${catkin_LIBRARIES}
  )
endif()
