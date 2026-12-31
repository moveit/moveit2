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

/* Tests that a PlanningSceneDisplay reload stops scene updates from the old PlanningSceneMonitor before the display
   tears down the state those updates read. */

#include <atomic>
#include <chrono>
#include <functional>
#include <future>
#include <memory>
#include <thread>

#include <gtest/gtest.h>
#include <rclcpp/rclcpp.hpp>

#include <moveit/planning_scene_monitor/planning_scene_monitor.hpp>
#include <moveit/planning_scene_rviz_plugin/planning_scene_display.hpp>
#include <moveit/robot_model_loader/robot_model_loader.hpp>

namespace
{
using namespace std::chrono_literals;

constexpr auto TIMEOUT = 10s;

const std::string URDF = R"(<?xml version="1.0"?>
<robot name="one_link"><link name="base_link"/></robot>)";
const std::string SRDF = R"(<?xml version="1.0"?>
<robot name="one_link"/>)";

// Counts scene updates that reach the display, and runs a hook inside clearRobotModel()
class TestDisplay : public moveit_rviz_plugin::PlanningSceneDisplay
{
public:
  explicit TestDisplay(rclcpp::Node::SharedPtr node)
    : PlanningSceneDisplay(/*listen_to_planning_scene=*/false, /*show_scene_robot=*/false), test_node_(std::move(node))
  {
  }

  // Runs loadRobotModel() on another thread, as the display's background job does, while this thread serves the
  // main loop
  bool reload()
  {
    std::future<void> load = std::async(std::launch::async, [this] { loadRobotModel(); });
    const auto deadline = std::chrono::steady_clock::now() + TIMEOUT;
    // Keep serving the main loop until loadRobotModel() returns, because it waits for main-loop jobs
    while (load.wait_for(1ms) != std::future_status::ready)
      executeMainLoopJobs();
    load.get();
    return std::chrono::steady_clock::now() <= deadline;
  }

  std::atomic<int> updates{ 0 };
  std::atomic<bool> update_saw_null_monitor{ false };
  // Called at the start of clearRobotModel(), where a subclass would invalidate its own state
  std::function<void()> on_clear;

protected:
  planning_scene_monitor::PlanningSceneMonitorPtr createPlanningSceneMonitor() override
  {
    robot_model_loader::RobotModelLoader::Options opt(URDF, SRDF);
    opt.load_kinematics_solvers = false;
    return std::make_shared<planning_scene_monitor::PlanningSceneMonitor>(
        test_node_, std::make_shared<robot_model_loader::RobotModelLoader>(test_node_, opt), "test_monitor");
  }

  void clearRobotModel() override
  {
    if (on_clear)
      on_clear();
    PlanningSceneDisplay::clearRobotModel();
  }

  // The real implementation needs an RViz context
  void onRobotModelLoaded() override
  {
  }

  // The base implementation dereferences the monitor; record what it would have seen instead
  void onSceneMonitorReceivedUpdate(planning_scene_monitor::PlanningSceneMonitor::SceneUpdateType /*type*/) override
  {
    if (!planning_scene_monitor_)
      update_saw_null_monitor = true;
    ++updates;
  }

private:
  rclcpp::Node::SharedPtr test_node_;
};

void sendSceneUpdate(const planning_scene_monitor::PlanningSceneMonitorPtr& monitor)
{
  moveit_msgs::msg::PlanningScene diff;
  diff.is_diff = true;
  ASSERT_TRUE(monitor->newPlanningSceneMessage(diff));
}

class PlanningSceneDisplayUpdatesTest : public ::testing::Test
{
protected:
  static void SetUpTestSuite()
  {
    rclcpp::init(0, nullptr);
  }

  static void TearDownTestSuite()
  {
    rclcpp::shutdown();
  }

  void SetUp() override
  {
    node_ = std::make_shared<rclcpp::Node>("test_planning_scene_display_updates");
    display_ = std::make_unique<TestDisplay>(node_);
    ASSERT_TRUE(display_->reload());
    old_monitor_ = display_->getPlanningSceneMonitor();
    ASSERT_TRUE(old_monitor_);

    // The display must receive the old monitor's updates before the reload, or the tests below prove nothing
    sendSceneUpdate(old_monitor_);
    ASSERT_EQ(display_->updates, 1);
  }

  void TearDown() override
  {
    display_.reset();
    old_monitor_.reset();
    node_.reset();
  }

  rclcpp::Node::SharedPtr node_;
  std::unique_ptr<TestDisplay> display_;
  // Something else holding the old monitor keeps it alive after the display releases it, as a copy from
  // getPlanningSceneMonitor() or a monitor that is still being destroyed would
  planning_scene_monitor::PlanningSceneMonitorPtr old_monitor_;
};
}  // namespace

// After a reload, updates from the old monitor must not reach the display
TEST_F(PlanningSceneDisplayUpdatesTest, ReloadStopsUpdatesFromOldMonitor)
{
  ASSERT_TRUE(display_->reload());
  ASSERT_NE(display_->getPlanningSceneMonitor(), old_monitor_);

  sendSceneUpdate(old_monitor_);
  EXPECT_EQ(display_->updates, 1) << "an update from the replaced monitor reached the display";
}

// The display must not receive updates while clearRobotModel() runs, because an override invalidates its own state
// there before it calls the base implementation, and the base implementation releases the monitor
TEST_F(PlanningSceneDisplayUpdatesTest, ReloadStopsUpdatesBeforeClearRobotModel)
{
  int updates_during_clear = -1;
  display_->on_clear = [this, &updates_during_clear] {
    const int before = display_->updates;
    sendSceneUpdate(old_monitor_);
    updates_during_clear = display_->updates - before;
  };
  ASSERT_TRUE(display_->reload());

  EXPECT_EQ(updates_during_clear, 0) << "an update reached the display while clearRobotModel() ran";
  EXPECT_FALSE(display_->update_saw_null_monitor);
}
