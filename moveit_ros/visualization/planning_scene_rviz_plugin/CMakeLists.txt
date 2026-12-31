add_library(
  moveit_planning_scene_rviz_plugin_core SHARED
  src/planning_scene_display.cpp src/background_processing.cpp
  include/moveit/planning_scene_rviz_plugin/planning_scene_display.hpp)
include(GenerateExportHeader)
generate_export_header(moveit_planning_scene_rviz_plugin_core)
target_include_directories(
  moveit_planning_scene_rviz_plugin_core
  PUBLIC $<BUILD_INTERFACE:${CMAKE_CURRENT_BINARY_DIR}>)
set_target_properties(moveit_planning_scene_rviz_plugin_core
                      PROPERTIES VERSION "${${PROJECT_NAME}_VERSION}")
target_link_libraries(
  moveit_planning_scene_rviz_plugin_core
  moveit_rviz_plugin_render_tools
  rclcpp::rclcpp
  moveit_ros_planning_interface::moveit_ros_planning_interface
  moveit_ros_planning::moveit_ros_planning
  ${moveit_msgs_TARGETS}
  pluginlib::pluginlib
  rviz_ogre_vendor::OgreMain
  rviz_ogre_vendor::OgreOverlay)
target_include_directories(moveit_planning_scene_rviz_plugin_core
                           PRIVATE "${OGRE_PREFIX_DIR}/include")

add_library(moveit_planning_scene_rviz_plugin SHARED src/plugin_init.cpp)
set_target_properties(moveit_planning_scene_rviz_plugin
                      PROPERTIES VERSION "${${PROJECT_NAME}_VERSION}")
target_link_libraries(
  moveit_planning_scene_rviz_plugin moveit_planning_scene_rviz_plugin_core
  ${QT_LIBRARIES} pluginlib::pluginlib rviz_ogre_vendor::OgreMain
  rviz_ogre_vendor::OgreOverlay)
target_include_directories(moveit_planning_scene_rviz_plugin
                           PRIVATE "${OGRE_PREFIX_DIR}/include")

install(DIRECTORY include/ DESTINATION include/moveit_ros_visualization)
install(
  FILES
    ${CMAKE_CURRENT_BINARY_DIR}/moveit_planning_scene_rviz_plugin_core_export.h
  DESTINATION include/moveit_ros_visualization)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_planning_scene_display
                  test/test_planning_scene_display.cpp)
  target_link_libraries(test_planning_scene_display
                        moveit_planning_scene_rviz_plugin_core)

  ament_add_gtest(test_planning_scene_display_updates
                  test/test_planning_scene_display_updates.cpp)
  target_link_libraries(test_planning_scene_display_updates
                        moveit_planning_scene_rviz_plugin_core)
endif()
