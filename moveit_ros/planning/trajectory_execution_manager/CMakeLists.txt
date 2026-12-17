add_library(moveit_trajectory_execution_manager SHARED
            src/trajectory_execution_manager.cpp)
include(GenerateExportHeader)
generate_export_header(moveit_trajectory_execution_manager)
target_include_directories(
  moveit_trajectory_execution_manager
  PUBLIC $<BUILD_INTERFACE:${CMAKE_CURRENT_BINARY_DIR}>)
set_target_properties(moveit_trajectory_execution_manager
                      PROPERTIES VERSION "${${PROJECT_NAME}_VERSION}")
target_link_libraries(
  moveit_trajectory_execution_manager
  moveit_planning_scene_monitor
  moveit_core::moveit_core
  moveit_ros_occupancy_map_monitor::moveit_ros_occupancy_map_monitor
  rclcpp::rclcpp
  pluginlib::pluginlib
  ${std_msgs_TARGETS}
  ${sensor_msgs_TARGETS}
  ${moveit_msgs_TARGETS}
  tf2_eigen::tf2_eigen)

install(DIRECTORY include/ DESTINATION include/moveit_ros_planning)
install(
  FILES ${CMAKE_CURRENT_BINARY_DIR}/moveit_trajectory_execution_manager_export.h
  DESTINATION include/moveit_ros_planning)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)

  ament_add_gtest(test_no_controller_manager
                  test/test_no_controller_manager.cpp)
  target_link_libraries(
    test_no_controller_manager moveit_trajectory_execution_manager
    moveit_core::moveit_test_utils rclcpp::rclcpp)
endif()

if(CATKIN_ENABLE_TESTING)
  # This needs further cleanup before it can run
  # add_library(test_controller_manager_plugin
  # test/test_moveit_controller_manager_plugin.cpp)
  # set_target_properties(test_controller_manager_plugin PROPERTIES VERSION
  # "${${PROJECT_NAME}_VERSION}")
  # target_link_libraries(test_controller_manager_plugin
  # moveit_trajectory_execution_manager ${catkin_LIBRARIES} ${Boost_LIBRARIES})
  #
  # find_package(moveit_resources_panda_moveit_config REQUIRED)
  # find_package(rostest REQUIRED) add_rostest_gtest(test_execution_manager
  # test/test_execution_manager.test test/test_execution_manager.cpp)
  # target_link_libraries(test_execution_manager
  # moveit_trajectory_execution_manager ${catkin_LIBRARIES} ${Boost_LIBRARIES})
endif()

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_trajectory_execution_manager_lifecycle
                  test/test_trajectory_execution_manager_lifecycle.cpp)
  target_link_libraries(test_trajectory_execution_manager_lifecycle
                        moveit_trajectory_execution_manager)
endif()
