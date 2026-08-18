find_package(ament_cmake_gtest REQUIRED)
find_package(ament_cmake_gmock REQUIRED)
find_package(ros_testing REQUIRED)
find_package(moveit_resources_prbt_support REQUIRED)
find_package(moveit_resources_prbt_moveit_config REQUIRED)
find_package(tf2_eigen_kdl REQUIRED)

find_package(${PROJECT_NAME}_testutils REQUIRED)

# Add test directory as include directory
include_directories(${CMAKE_CURRENT_SOURCE_DIR})

# pilz_industrial_motion_testhelpers
add_library(${PROJECT_NAME}_test_utils test_utils.cpp)
target_link_libraries(
  ${PROJECT_NAME}_test_utils
  pilz_industrial_motion_planner
#  moveit_ros_planning::moveit_ros_planning
  )

# Install to lib/ (on AMENT_PREFIX_PATH → LD_LIBRARY_PATH) so the installed
# unit-test binaries resolve it on Resolute, where they otherwise fail at load
# with "libpilz_industrial_motion_planner_test_utils.so: cannot open shared
# object". Older distros tolerate this because the build-tree path remains
# visible to the loader.
install(TARGETS ${PROJECT_NAME}_test_utils LIBRARY DESTINATION lib)

# Unit tests
add_subdirectory(unit_tests)

# Integration tests
add_subdirectory(integration_tests)
# Install test data
install(DIRECTORY test_data DESTINATION share/${PROJECT_NAME})
