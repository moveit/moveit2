if(BUILD_TESTING)
  add_executable(cancel_action cancel_action.cpp)
  target_link_libraries(
    cancel_action
    PUBLIC moveit_core::moveit_core
           moveit_ros_planning_interface::moveit_ros_planning_interface)

  # TODO (vatanaksoytezer / andyze: Flaky behaviour, investigate and re-enable
  # this test asap) Basic integration tests
  # ament_add_gtest_executable(test_basic_integration test_basic_integration.cpp
  # ) ament_target_dependencies(test_basic_integration
  # ${THIS_PACKAGE_INCLUDE_DEPENDS})
  # add_ros_test(launch/test_basic_integration.test.py TIMEOUT 50 ARGS
  # "test_binary_dir:=${CMAKE_CURRENT_BINARY_DIR}")

  install(
    TARGETS cancel_action
    ARCHIVE DESTINATION lib
    LIBRARY DESTINATION lib
    RUNTIME DESTINATION lib/moveit_hybrid_planning
    INCLUDES
    DESTINATION include/moveit_hybrid_planning)

endif()
