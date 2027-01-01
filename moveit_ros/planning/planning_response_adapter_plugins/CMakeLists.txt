generate_parameter_library(default_response_adapter_parameters
                           res/default_response_adapter_params.yaml)

add_library(
  moveit_default_planning_response_adapter_plugins SHARED
  src/add_ruckig_traj_smoothing.cpp src/add_time_optimal_parameterization.cpp
  src/display_motion_path.cpp src/validate_path.cpp)

set_target_properties(moveit_default_planning_response_adapter_plugins
                      PROPERTIES VERSION "${${PROJECT_NAME}_VERSION}")
target_link_libraries(
  moveit_default_planning_response_adapter_plugins
  default_response_adapter_parameters Boost::headers moveit_core::moveit_core
  rclcpp::rclcpp pluginlib::pluginlib)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_validate_solution test/test_validate_solution.cpp)
  target_link_libraries(test_validate_solution moveit_core::moveit_core
                        rclcpp::rclcpp pluginlib::pluginlib)
  target_compile_definitions(
    test_validate_solution
    PRIVATE
      VALIDATE_SOLUTION_LIBRARY="$<TARGET_FILE:moveit_default_planning_response_adapter_plugins>"
  )
  add_dependencies(test_validate_solution
                   moveit_default_planning_response_adapter_plugins)
endif()
