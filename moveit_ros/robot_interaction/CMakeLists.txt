cmake_minimum_required(VERSION 3.22)
project(moveit_ros_robot_interaction LANGUAGES CXX)

# Common cmake code applied to all moveit packages
find_package(moveit_common REQUIRED)
moveit_package()

find_package(moveit_core REQUIRED)
find_package(moveit_ros_planning REQUIRED)
find_package(interactive_markers REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_eigen REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(rclcpp REQUIRED)

set(THIS_PACKAGE_INCLUDE_DEPENDS
    moveit_core
    moveit_ros_planning
    interactive_markers
    tf2
    tf2_eigen
    tf2_ros
    tf2_geometry_msgs)

include_directories(include)

add_library(
  moveit_robot_interaction SHARED
  src/interactive_marker_helpers.cpp src/kinematic_options.cpp
  src/kinematic_options_map.cpp src/locked_robot_state.cpp
  src/interaction_handler.cpp src/robot_interaction.cpp)
include(GenerateExportHeader)
generate_export_header(moveit_robot_interaction)
target_include_directories(
  moveit_robot_interaction
  PUBLIC $<BUILD_INTERFACE:${CMAKE_CURRENT_BINARY_DIR}>)
set_target_properties(
  moveit_robot_interaction PROPERTIES VERSION
                                      "${moveit_ros_robot_interaction_VERSION}")
target_link_libraries(
  moveit_robot_interaction
  moveit_core::moveit_core
  #moveit_ros_planning::moveit_ros_planning
  interactive_markers::interactive_markers
  #tf2::tf2
  #tf2_eigen::tf2_eigen
  #tf2_ros::tf2_ros
  #tf2_geometry_msgs::tf2_geometry_msgs
  )

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(locked_robot_state_test test/locked_robot_state_test.cpp)
  target_link_libraries(locked_robot_state_test moveit_robot_interaction)
endif()

# Create an umbrella INTERFACE target so downstream packages can use
# moveit_ros_robot_interaction::moveit_ros_robot_interaction to link all
# libraries at once.
add_library(moveit_ros_robot_interaction INTERFACE)
target_link_libraries(moveit_ros_robot_interaction
                      INTERFACE moveit_robot_interaction)

install(
  TARGETS moveit_ros_robot_interaction moveit_robot_interaction
  EXPORT moveit_ros_robot_interactionTargets
  LIBRARY DESTINATION lib
  ARCHIVE DESTINATION lib
  RUNTIME DESTINATION bin
  INCLUDES
  DESTINATION include/moveit_ros_robot_interaction)

install(DIRECTORY include/ DESTINATION include/moveit_ros_robot_interaction)
install(FILES ${CMAKE_CURRENT_BINARY_DIR}/moveit_robot_interaction_export.h
        DESTINATION include/moveit_ros_robot_interaction)

install(DIRECTORY resources DESTINATION share/moveit_ros_robot_interaction)

ament_export_targets(moveit_ros_robot_interactionTargets HAS_LIBRARY_TARGET)
#ament_export_dependencies(${THIS_PACKAGE_INCLUDE_DEPENDS})

ament_package()
