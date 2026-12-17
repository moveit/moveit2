/*********************************************************************
 * Software License Agreement (BSD License)
 *
 *  Copyright (c) 2026, PickNik Inc.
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

// Creating and destroying a TrajectoryExecutionManager with a controller manager plugin loaded used to crash or
// hang, and creating one without a plugin dereferenced a null node.

#include <gtest/gtest.h>

#include <rclcpp/rclcpp.hpp>

#include <moveit/planning_scene_monitor/current_state_monitor.hpp>
#include <moveit/trajectory_execution_manager/trajectory_execution_manager.hpp>
#include <moveit/utils/robot_model_test_utils.hpp>

#include <memory>
#include <string>
#include <vector>

namespace
{
const std::string CONTROLLER_NAME = "panda_arm_controller";

std::shared_ptr<rclcpp::Node> makeNode(const std::vector<rclcpp::Parameter>& parameters)
{
  rclcpp::NodeOptions options;
  options.parameter_overrides(parameters);
  options.automatically_declare_parameters_from_overrides(true);
  return std::make_shared<rclcpp::Node>("trajectory_execution_manager_lifecycle_test", options);
}

std::vector<rclcpp::Parameter> simpleControllerManagerParameters()
{
  const std::string prefix = "moveit_simple_controller_manager." + CONTROLLER_NAME + ".";
  return {
    rclcpp::Parameter("moveit_controller_manager", "moveit_simple_controller_manager/MoveItSimpleControllerManager"),
    rclcpp::Parameter("moveit_simple_controller_manager.controller_names", std::vector<std::string>{ CONTROLLER_NAME }),
    rclcpp::Parameter(prefix + "type", "FollowJointTrajectory"),
    rclcpp::Parameter(prefix + "action_ns", "follow_joint_trajectory"),
    rclcpp::Parameter(prefix + "default", true),
    rclcpp::Parameter(prefix + "joints",
                      std::vector<std::string>{ "panda_joint1", "panda_joint2", "panda_joint3", "panda_joint4",
                                                "panda_joint5", "panda_joint6", "panda_joint7" })
  };
}

std::unique_ptr<trajectory_execution_manager::TrajectoryExecutionManager>
makeManager(const std::shared_ptr<rclcpp::Node>& node, const moveit::core::RobotModelConstPtr& robot_model)
{
  auto tf_buffer = std::make_shared<tf2_ros::Buffer>(node->get_clock());
  auto csm = std::make_shared<planning_scene_monitor::CurrentStateMonitor>(node, robot_model, tf_buffer, false);
  return std::make_unique<trajectory_execution_manager::TrajectoryExecutionManager>(node, robot_model, csm);
}
}  // namespace

// The controller manager plugin creates an action client on the manager's private node. The node and executor used to
// outlive the plugin library, so destroying them called into unloaded code and segfaulted. Destroying the manager right
// after creating it could also cancel its private executor before spin() started, so join() hung forever.
TEST(TrajectoryExecutionManagerLifecycle, DestroyWithControllerPluginLoaded)
{
  const moveit::core::RobotModelPtr robot_model = moveit::core::loadTestingRobotModel("panda");
  const std::shared_ptr<rclcpp::Node> node = makeNode(simpleControllerManagerParameters());
  for (int i = 0; i < 20; ++i)
  {
    auto manager = makeManager(node, robot_model);
    ASSERT_NE(manager->getControllerManager(), nullptr);
    std::vector<std::string> controllers;
    manager->getControllerManager()->getControllersList(controllers);
    ASSERT_EQ(controllers, std::vector<std::string>{ CONTROLLER_NAME });
  }
}

// With no controller manager plugin selected, initialize() used to dereference the null private node. It should log
// that no paths can be executed and leave the manager without a controller manager.
TEST(TrajectoryExecutionManagerLifecycle, NoControllerPluginSelected)
{
  const moveit::core::RobotModelPtr robot_model = moveit::core::loadTestingRobotModel("panda");
  const std::shared_ptr<rclcpp::Node> node = makeNode({ rclcpp::Parameter("moveit_controller_manager", "") });
  auto manager = makeManager(node, robot_model);
  EXPECT_EQ(manager->getControllerManager(), nullptr);
  EXPECT_EQ(manager->getControllerManagerNode(), nullptr);
}

// If the selected plugin fails to load, initialize() catches the exception, keeps the private node it already created,
// and the manager has no controller manager. Creating and destroying it must not crash.
TEST(TrajectoryExecutionManagerLifecycle, SelectedControllerPluginFailsToLoad)
{
  const moveit::core::RobotModelPtr robot_model = moveit::core::loadTestingRobotModel("panda");
  const std::shared_ptr<rclcpp::Node> node =
      makeNode({ rclcpp::Parameter("moveit_controller_manager", "nonexistent_package/NonexistentControllerManager") });
  auto manager = makeManager(node, robot_model);
  EXPECT_EQ(manager->getControllerManager(), nullptr);
  EXPECT_NE(manager->getControllerManagerNode(), nullptr);
}

int main(int argc, char** argv)
{
  rclcpp::init(argc, argv);
  ::testing::InitGoogleTest(&argc, argv);
  const int result = RUN_ALL_TESTS();
  rclcpp::shutdown();
  return result;
}
