cmake_minimum_required(VERSION 3.22)
project(moveit_servo_demos LANGUAGES CXX)

# Common cmake code applied to all moveit packages
find_package(moveit_common REQUIRED)
moveit_package()

find_package(ament_cmake REQUIRED)
find_package(moveit_core REQUIRED)
find_package(moveit_servo REQUIRED)
find_package(rclcpp REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(tf2_ros REQUIRED)

# Demos of the C++ interface of servo: joint jog, twist and pose commands
foreach(demo IN ITEMS demo_joint_jog demo_twist demo_pose)
  add_executable(${demo} src/${demo}.cpp)
  target_link_libraries(
    ${demo} moveit_core::moveit_core moveit_servo::moveit_servo_lib_cpp
    rclcpp::rclcpp tf2_geometry_msgs::tf2_geometry_msgs tf2_ros::tf2_ros)
endforeach()

install(TARGETS demo_joint_jog demo_twist demo_pose
        RUNTIME DESTINATION lib/moveit_servo_demos)

install(DIRECTORY launch config DESTINATION share/moveit_servo_demos)

if(BUILD_TESTING)
  find_package(ros_testing REQUIRED)

  # Run the demos without RViz and check that the arm moves
  add_ros_test(tests/launch/servo_demos.test.py TIMEOUT 240)
  add_ros_test(tests/launch/servo_demo_ros_api.test.py TIMEOUT 180)
endif()

ament_package()
