/*********************************************************************
 * Software License Agreement (BSD License)
 *
 *  Copyright (c) 2023, PickNik Inc.
 *  All rights reserved.
 *
 *  Redistribution and use in source and binary forms, with or without
 *  modification, are permitted provided that the following conditions
 *  are met:
 *
 *   * Redistributions of source code must retain the above copyright
 *     notice, this list of conditions and the following disclaimer.
 *   * Redistributions in binary form must reproduce the above
 *     copyright notice, this list of conditions and the following
 *     disclaimer in the documentation and/or other materials provided
 *     with the distribution.
 *   * Neither the name of PickNik Inc. nor the names of its
 *     contributors may be used to endorse or promote products derived
 *     from this software without specific prior written permission.
 *
 *  THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
 *  "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
 *  LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS
 *  FOR A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE
 *  COPYRIGHT OWNER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT,
 *  INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING,
 *  BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES;
 *  LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER
 *  CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT
 *  LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN
 *  ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
 *  POSSIBILITY OF SUCH DAMAGE.
 *********************************************************************/

/* Author    : V Mohammed Ibrahim
   Desc      : ROS API integration tests
   Title     : test_ros_integration.cpp
   Project   : moveit_servo
   Created   : 07/23/2023
*/

#include "servo_ros_fixture.hpp"
#include <control_msgs/msg/joint_jog.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/twist_stamped.hpp>
#include <algorithm>
#include <cmath>
#include <memory>
#include <mutex>
#include <vector>

/**
 * Order of joints in joint state message
 *
 * - panda_finger_joint1
 * - panda_joint1
 * - panda_joint2
 * - panda_finger_joint2
 * - panda_joint3
 * - panda_joint4
 * - panda_joint5
 * - panda_joint6
 * - panda_joint7 --> index 8
 */

namespace
{
const int NUM_COMMANDS = 10;
}

namespace
{
TEST_F(ServoRosFixture, testJointJog)
{
  waitForJointStates();

  auto joint_jog_publisher = servo_test_node_->create_publisher<control_msgs::msg::JointJog>(
      "/servo_node/delta_joint_cmds", rclcpp::SystemDefaultsQoS());

  // Call input type service
  auto request = std::make_shared<moveit_msgs::srv::ServoCommandType::Request>();
  request->command_type = moveit_msgs::srv::ServoCommandType::Request::JOINT_JOG;
  auto response = switch_input_client_->async_send_request(request);
  ASSERT_EQ(response.get()->success, true);

  ASSERT_NE(state_count_, 0);

  control_msgs::msg::JointJog jog_cmd;

  jog_cmd.header.frame_id = "panda_link0";
  jog_cmd.joint_names.resize(7);
  jog_cmd.velocities.resize(7);
  jog_cmd.joint_names = { "panda_joint1", "panda_joint2", "panda_joint3", "panda_joint4",
                          "panda_joint5", "panda_joint6", "panda_joint7" };

  std::fill(jog_cmd.velocities.begin(), jog_cmd.velocities.end(), 0.0);

  jog_cmd.velocities[6] = 0.5;

  size_t count = 0;
  while (rclcpp::ok() && count < NUM_COMMANDS)
  {
    jog_cmd.header.stamp = servo_test_node_->now();
    joint_jog_publisher->publish(jog_cmd);
    count++;
    rclcpp::sleep_for(std::chrono::milliseconds(100));
  }

  ASSERT_GE(traj_count_, NUM_COMMANDS);

  moveit_servo::StatusCode status = status_;
  RCLCPP_INFO_STREAM(servo_test_node_->get_logger(), "Status after jointjog: " << static_cast<size_t>(status));
  ASSERT_EQ(status_, moveit_servo::StatusCode::NO_WARNING);

  // Ensure error when number of commands doesn't match number of joints
  int traj_count_before = traj_count_;
  jog_cmd.velocities.pop_back();
  jog_cmd.header.stamp = servo_test_node_->now();
  joint_jog_publisher->publish(jog_cmd);
  rclcpp::sleep_for(std::chrono::milliseconds(100));
  ASSERT_EQ(status_, moveit_servo::StatusCode::INVALID);
  jog_cmd.velocities.push_back(1.0);
  jog_cmd.velocities.push_back(1.0);
  jog_cmd.header.stamp = servo_test_node_->now();
  joint_jog_publisher->publish(jog_cmd);
  rclcpp::sleep_for(std::chrono::milliseconds(100));
  ASSERT_EQ(status_, moveit_servo::StatusCode::INVALID);

  // No additional trajectories were generated with the invalid commands
  ASSERT_EQ(traj_count_, traj_count_before);
  status = status_;
  RCLCPP_INFO_STREAM(servo_test_node_->get_logger(), "Status after invalid jointjog: " << static_cast<size_t>(status));
}

TEST_F(ServoRosFixture, testTwist)
{
  waitForJointStates();

  auto twist_publisher = servo_test_node_->create_publisher<geometry_msgs::msg::TwistStamped>(
      "/servo_node/delta_twist_cmds", rclcpp::SystemDefaultsQoS());

  auto request = std::make_shared<moveit_msgs::srv::ServoCommandType::Request>();
  request->command_type = moveit_msgs::srv::ServoCommandType::Request::TWIST;
  auto response = switch_input_client_->async_send_request(request);
  ASSERT_EQ(response.get()->success, true);

  ASSERT_NE(state_count_, 0);

  geometry_msgs::msg::TwistStamped twist_cmd;
  twist_cmd.header.frame_id = "panda_link0";  // Planning frame
  twist_cmd.twist.linear.x = 0.0;
  twist_cmd.twist.linear.y = 0.0;
  twist_cmd.twist.linear.z = 0.0;
  twist_cmd.twist.angular.x = 0.0;
  twist_cmd.twist.angular.y = 0.0;
  twist_cmd.twist.angular.z = 0.5;

  size_t count = 0;
  while (rclcpp::ok() && count < NUM_COMMANDS)
  {
    twist_cmd.header.stamp = servo_test_node_->now();
    twist_publisher->publish(twist_cmd);
    count++;
    rclcpp::sleep_for(std::chrono::milliseconds(100));
  }

  ASSERT_GE(traj_count_, NUM_COMMANDS);

  moveit_servo::StatusCode status = status_;
  RCLCPP_INFO_STREAM(servo_test_node_->get_logger(), "Status after twist: " << static_cast<size_t>(status));
  ASSERT_EQ(status_, moveit_servo::StatusCode::NO_WARNING);
}

TEST_F(ServoRosFixture, testPose)
{
  waitForJointStates();

  auto pose_publisher = servo_test_node_->create_publisher<geometry_msgs::msg::PoseStamped>(
      "/servo_node/pose_target_cmds", rclcpp::SystemDefaultsQoS());

  auto request = std::make_shared<moveit_msgs::srv::ServoCommandType::Request>();
  request->command_type = moveit_msgs::srv::ServoCommandType::Request::POSE;
  auto response = switch_input_client_->async_send_request(request);
  ASSERT_EQ(response.get()->success, true);

  geometry_msgs::msg::PoseStamped pose_cmd;
  pose_cmd.header.frame_id = "panda_link0";  // Planning frame

  pose_cmd.pose.position.x = 0.2;
  pose_cmd.pose.position.y = -0.2;
  pose_cmd.pose.position.z = 0.6;
  pose_cmd.pose.orientation.x = 0.7071;
  pose_cmd.pose.orientation.y = -0.7071;
  pose_cmd.pose.orientation.z = 0.0;
  pose_cmd.pose.orientation.w = 0.0;

  ASSERT_NE(state_count_, 0);

  size_t count = 0;
  while (rclcpp::ok() && count < NUM_COMMANDS)
  {
    pose_cmd.header.stamp = servo_test_node_->now();
    pose_publisher->publish(pose_cmd);
    count++;
    rclcpp::sleep_for(std::chrono::milliseconds(100));
  }

  ASSERT_GE(traj_count_, NUM_COMMANDS);

  moveit_servo::StatusCode status = status_;
  RCLCPP_INFO_STREAM(servo_test_node_->get_logger(), "Status after pose: " << static_cast<size_t>(status));
  ASSERT_EQ(status_, moveit_servo::StatusCode::NO_WARNING);
}

// Waits until the publisher is matched with at least one subscription, so published commands are not dropped
bool waitForSubscription(const rclcpp::PublisherBase::SharedPtr& publisher)
{
  for (size_t count = 0; rclcpp::ok() && count < 100 && publisher->get_subscription_count() == 0; ++count)
  {
    rclcpp::sleep_for(std::chrono::milliseconds(20));
  }
  return publisher->get_subscription_count() > 0;
}

TEST_F(ServoRosFixture, testFutureStampedTwistExpires)
{
  // A command stamped ahead of Servo's clock (e.g. publisher clock skew) must still expire
  // incoming_command_timeout after it was received. https://github.com/moveit/moveit2/issues/4033
  const auto incoming_command_timeout = std::chrono::milliseconds(500);  // config/test_config_panda.yaml
  const auto halt_margin = std::chrono::milliseconds(1000);
  const auto observation_window = std::chrono::milliseconds(1000);
  constexpr double stamp_offset_s = 5.0;

  waitForJointStates();

  // Shared with the subscription callback by value, so it outlives any callback still running after the test body
  struct PositionsState
  {
    std::mutex mutex;
    std::vector<double> latest;
  };
  const auto positions = std::make_shared<PositionsState>();
  auto positions_subscriber = servo_test_node_->create_subscription<sensor_msgs::msg::JointState>(
      "/joint_states", rclcpp::SystemDefaultsQoS(),
      [positions](const sensor_msgs::msg::JointState::ConstSharedPtr& msg) {
        const std::lock_guard<std::mutex> lock(positions->mutex);
        positions->latest = msg->position;
      });
  const auto get_positions = [positions]() {
    const std::lock_guard<std::mutex> lock(positions->mutex);
    return positions->latest;
  };
  const auto max_displacement = [](const std::vector<double>& a, const std::vector<double>& b) {
    double max_delta = 0.0;
    for (size_t i = 0; i < std::min(a.size(), b.size()); ++i)
    {
      max_delta = std::max(max_delta, std::abs(a[i] - b[i]));
    }
    return max_delta;
  };

  auto twist_publisher = servo_test_node_->create_publisher<geometry_msgs::msg::TwistStamped>(
      "/servo_node/delta_twist_cmds", rclcpp::SystemDefaultsQoS());

  auto request = std::make_shared<moveit_msgs::srv::ServoCommandType::Request>();
  request->command_type = moveit_msgs::srv::ServoCommandType::Request::TWIST;
  auto response = switch_input_client_->async_send_request(request);
  ASSERT_EQ(response.get()->success, true);

  ASSERT_TRUE(waitForSubscription(twist_publisher));
  for (size_t count = 0; rclcpp::ok() && count < 100 && get_positions().empty(); ++count)
  {
    rclcpp::sleep_for(std::chrono::milliseconds(20));
  }
  const std::vector<double> start_positions = get_positions();
  ASSERT_FALSE(start_positions.empty());

  geometry_msgs::msg::TwistStamped twist_cmd;
  twist_cmd.header.frame_id = "panda_link0";  // Planning frame
  twist_cmd.twist.angular.z = 0.5;

  for (size_t count = 0; rclcpp::ok() && count < 50; ++count)
  {
    twist_cmd.header.stamp = servo_test_node_->now() + rclcpp::Duration::from_seconds(stamp_offset_s);
    twist_publisher->publish(twist_cmd);
    rclcpp::sleep_for(std::chrono::milliseconds(20));
  }

  // The future-stamped command was executed while it was being received
  EXPECT_GT(max_displacement(start_positions, get_positions()), 0.01);

  // After the publisher stops, Servo must halt within the timeout, not when the stamp is reached
  rclcpp::sleep_for(incoming_command_timeout + halt_margin);
  const std::vector<double> halted_positions = get_positions();
  rclcpp::sleep_for(observation_window);
  EXPECT_LT(max_displacement(halted_positions, get_positions()), 1e-3);
}

TEST_F(ServoRosFixture, testNegativeStampIgnored)
{
  // A command with a negative header stamp cannot be converted to rclcpp::Time. Servo must ignore it
  // instead of throwing, and keep executing valid commands afterwards.
  waitForJointStates();

  auto twist_publisher = servo_test_node_->create_publisher<geometry_msgs::msg::TwistStamped>(
      "/servo_node/delta_twist_cmds", rclcpp::SystemDefaultsQoS());

  auto request = std::make_shared<moveit_msgs::srv::ServoCommandType::Request>();
  request->command_type = moveit_msgs::srv::ServoCommandType::Request::TWIST;
  auto response = switch_input_client_->async_send_request(request);
  ASSERT_EQ(response.get()->success, true);

  geometry_msgs::msg::TwistStamped twist_cmd;
  twist_cmd.header.frame_id = "panda_link0";  // Planning frame
  twist_cmd.twist.angular.z = 0.5;

  // Make sure Servo receives the negative-stamped commands, otherwise the test passes without exercising them
  ASSERT_TRUE(waitForSubscription(twist_publisher));

  twist_cmd.header.stamp.sec = -1;
  for (size_t count = 0; rclcpp::ok() && count < 10; ++count)
  {
    twist_publisher->publish(twist_cmd);
    rclcpp::sleep_for(std::chrono::milliseconds(20));
  }
  rclcpp::sleep_for(std::chrono::milliseconds(200));

  const int traj_count_before = traj_count_;
  for (size_t count = 0; rclcpp::ok() && count < 25; ++count)
  {
    twist_cmd.header.stamp = servo_test_node_->now();
    twist_publisher->publish(twist_cmd);
    rclcpp::sleep_for(std::chrono::milliseconds(20));
  }
  EXPECT_GT(traj_count_, traj_count_before);
}

}  // namespace

int main(int argc, char** argv)
{
  rclcpp::init(argc, argv);
  ::testing::InitGoogleTest(&argc, argv);
  int result = RUN_ALL_TESTS();
  rclcpp::shutdown();
  return result;
}
