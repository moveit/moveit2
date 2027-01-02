/*********************************************************************
 * Software License Agreement (BSD License)
 *
 *  Copyright (c) 2027, Yu-Rong Wu.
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
 *   * Neither the name of the copyright holder nor the names of its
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

#include <moveit/planning_interface/planning_response_adapter.hpp>
#include <moveit/planning_scene/planning_scene.hpp>
#include <moveit/robot_trajectory/robot_trajectory.hpp>
#include <class_loader/class_loader.hpp>
#include <geometric_shapes/shapes.h>
#include <srdfdom/model.h>
#include <urdf_parser/urdf_parser.h>
#include <visualization_msgs/msg/marker_array.hpp>
#include <rclcpp/rclcpp.hpp>
#include <gtest/gtest.h>

#include <chrono>
#include <cstdint>
#include <map>
#include <set>
#include <string>
#include <thread>
#include <vector>

namespace
{
using Marker = visualization_msgs::msg::Marker;
using MarkerArray = visualization_msgs::msg::MarkerArray;
using ErrorCode = moveit_msgs::msg::MoveItErrorCodes;
using namespace std::chrono_literals;

class ValidateSolutionTest : public ::testing::Test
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
    const auto urdf_model = urdf::parseURDF(R"(
      <robot name="sphere_slider">
        <link name="world"/>
        <link name="tool"><collision><geometry><sphere radius="0.05"/></geometry></collision></link>
        <joint name="slide" type="prismatic">
          <parent link="world"/><child link="tool"/>
          <axis xyz="1 0 0"/><limit lower="-1" upper="1" velocity="1" effort="10"/>
        </joint>
      </robot>)");
    ASSERT_TRUE(urdf_model);
    auto srdf_model = std::make_shared<srdf::Model>();
    ASSERT_TRUE(srdf_model->initString(*urdf_model, R"(
      <robot name="sphere_slider"><group name="arm"><joint name="slide"/></group></robot>)"));
    model_ = std::make_shared<moveit::core::RobotModel>(urdf_model, srdf_model);
    ASSERT_NE(model_->getJointModelGroup("arm"), nullptr);
    scene_ = std::make_shared<planning_scene::PlanningScene>(model_);
    addSphere("object", 0.0);

    // Directly load the test build's plugin, not a possibly installed underlay.
    loader_ = std::make_unique<class_loader::ClassLoader>(VALIDATE_SOLUTION_LIBRARY);
    adapter_ = loader_->createInstance<planning_interface::PlanningResponseAdapter>(
        "default_planning_response_adapters::ValidateSolution");
    node_ = std::make_shared<rclcpp::Node>("adapter", "/moveit_validate_solution_test");
    listener_ = std::make_shared<rclcpp::Node>("listener", "/moveit_validate_solution_test");
    subscriber_ = listener_->create_subscription<MarkerArray>("display_contacts", rclcpp::SystemDefaultsQoS(),
                                                              [this](const MarkerArray::ConstSharedPtr& msg) {
                                                                received_.push_back(*msg);
                                                              });
    adapter_->initialize(node_, "");
    executor_ = std::make_unique<rclcpp::executors::SingleThreadedExecutor>();
    executor_->add_node(node_);
    executor_->add_node(listener_);
    ASSERT_TRUE(waitFor(
        [this] { return subscriber_->get_publisher_count() == 1 && node_->count_subscribers("display_contacts") == 1; },
        5s))
        << "Contact publisher/subscriber did not discover each other";
  }

  void addSphere(const std::string& object_id, double y)
  {
    Eigen::Isometry3d pose = Eigen::Isometry3d::Identity();
    pose.translation().y() = y;
    scene_->getWorldNonConst()->addToObject(object_id, std::make_shared<shapes::Sphere>(0.05), pose);
  }

  template <typename Predicate>
  bool waitFor(Predicate predicate, std::chrono::milliseconds timeout)
  {
    const auto deadline = std::chrono::steady_clock::now() + timeout;
    do
    {
      executor_->spin_some();
      if (predicate())
        return true;
      std::this_thread::sleep_for(10ms);
    } while (std::chrono::steady_clock::now() < deadline);
    executor_->spin_some();
    return predicate();
  }

  void adapt(const std::vector<double>& positions, const std::vector<std::size_t>& invalid_indices,
             planning_interface::PlanningResponseAdapter& adapter)
  {
    received_.clear();
    planning_interface::MotionPlanRequest request;
    request.group_name = "arm";
    auto trajectory = std::make_shared<robot_trajectory::RobotTrajectory>(model_, request.group_name);
    moveit::core::RobotState state(model_);
    state.setToDefaultValues();
    for (std::size_t i = 0; i < positions.size(); ++i)
    {
      state.setVariablePosition("slide", positions[i]);
      state.update();
      trajectory->addSuffixWayPoint(state, i == 0 ? 0.0 : 0.1);
    }
    std::vector<std::size_t> actual_indices;
    EXPECT_EQ(scene_->isPathValid(*trajectory, request.path_constraints, request.group_name, false, &actual_indices),
              invalid_indices.empty());
    EXPECT_EQ(actual_indices, invalid_indices);
    planning_interface::MotionPlanResponse response;
    response.trajectory = trajectory;
    response.error_code.val = ErrorCode::SUCCESS;
    adapter.adapt(scene_, request, response);
    EXPECT_EQ(response.error_code.val, invalid_indices.empty() ? ErrorCode::SUCCESS : ErrorCode::INVALID_MOTION_PLAN);
    ASSERT_EQ(response.trajectory, trajectory);
    ASSERT_EQ(trajectory->getWayPointCount(), positions.size());
    for (std::size_t i = 0; i < positions.size(); ++i)
    {
      EXPECT_DOUBLE_EQ(trajectory->getWayPoint(i).getVariablePosition("slide"), positions[i]);
      EXPECT_DOUBLE_EQ(trajectory->getWayPointDurationFromPrevious(i), i == 0 ? 0.0 : 0.1);
    }
  }

  void expectMarkers(const std::map<std::string, std::size_t>& expected_counts)
  {
    ASSERT_TRUE(waitFor([this] { return !received_.empty(); }, 5s)) << "No contact MarkerArray received";
    EXPECT_FALSE(waitFor([this] { return received_.size() > 1; }, 100ms));
    ASSERT_EQ(received_.size(), 1u);
    const auto& markers = received_.front().markers;
    ASSERT_FALSE(markers.empty());
    EXPECT_EQ(markers.front().action, Marker::DELETEALL);
    EXPECT_TRUE(markers.front().ns.empty());
    std::map<std::string, std::size_t> actual_counts;
    std::set<std::pair<std::string, std::int32_t>> keys;
    for (std::size_t i = 1; i < markers.size(); ++i)
    {
      const auto& marker = markers[i];
      EXPECT_EQ(marker.action, Marker::ADD);
      EXPECT_EQ(marker.type, Marker::SPHERE);
      EXPECT_EQ(marker.header.frame_id, scene_->getPlanningFrame());
      EXPECT_TRUE(keys.emplace(marker.ns, marker.id).second) << "Duplicate marker: " << marker.ns << ", " << marker.id;
      // IDs are consecutive within a namespace and restart on the next batch.
      EXPECT_EQ(marker.id, static_cast<std::int32_t>(actual_counts[marker.ns]++));
    }
    EXPECT_EQ(actual_counts, expected_counts);
  }

  void expectX(const std::vector<double>& expected_x)
  {
    ASSERT_EQ(received_.size(), 1u);
    const auto& markers = received_.front().markers;
    ASSERT_EQ(markers.size(), expected_x.size() + 1);
    for (std::size_t i = 0; i < expected_x.size(); ++i)
      EXPECT_NEAR(markers[i + 1].pose.position.x, expected_x[i], 1e-8);
  }

  moveit::core::RobotModelPtr model_;
  planning_scene::PlanningScenePtr scene_;
  std::unique_ptr<class_loader::ClassLoader> loader_;
  planning_interface::PlanningResponseAdapterPtr adapter_;
  rclcpp::Node::SharedPtr node_;
  rclcpp::Node::SharedPtr listener_;
  std::vector<MarkerArray> received_;
  rclcpp::Subscription<MarkerArray>::SharedPtr subscriber_;
  std::unique_ptr<rclcpp::executors::SingleThreadedExecutor> executor_;
};

TEST_F(ValidateSolutionTest, CollisionFreeTrajectory)
{
  ASSERT_NO_FATAL_FAILURE(adapt({ -0.30, -0.25, -0.30 }, {}, *adapter_));
  EXPECT_FALSE(waitFor([this] { return !received_.empty(); }, 100ms));
}

TEST_F(ValidateSolutionTest, SingleInvalidWaypoint)
{
  ASSERT_NO_FATAL_FAILURE(adapt({ -0.30, -0.08, -0.30 }, { 1 }, *adapter_));
  ASSERT_NO_FATAL_FAILURE(expectMarkers({ { "object=tool", 1 } }));
  expectX({ -0.04 });
}

TEST_F(ValidateSolutionTest, SamePairAcrossInvalidWaypoints)
{
  ASSERT_NO_FATAL_FAILURE(adapt({ -0.30, -0.08, -0.04, -0.30 }, { 1, 2 }, *adapter_));
  ASSERT_NO_FATAL_FAILURE(expectMarkers({ { "object=tool", 2 } }));
  expectX({ -0.04, -0.02 });
}

TEST_F(ValidateSolutionTest, ReversedWaypointsAndNewBatch)
{
  ASSERT_NO_FATAL_FAILURE(adapt({ -0.30, -0.04, -0.08, -0.30 }, { 1, 2 }, *adapter_));
  ASSERT_NO_FATAL_FAILURE(expectMarkers({ { "object=tool", 2 } }));
  expectX({ -0.02, -0.04 });
  ASSERT_NO_FATAL_FAILURE(adapt({ -0.30, -0.08, -0.30 }, { 1 }, *adapter_));
  ASSERT_NO_FATAL_FAILURE(expectMarkers({ { "object=tool", 1 } }));
  expectX({ -0.04 });
}

TEST_F(ValidateSolutionTest, MultipleContactsAndNamespaces)
{
  addSphere("object", 0.03);
  addSphere("other", -0.03);
  ASSERT_NO_FATAL_FAILURE(adapt({ -0.30, -0.08, -0.04, -0.30 }, { 1, 2 }, *adapter_));
  expectMarkers({ { "object=tool", 4 }, { "other=tool", 2 } });
}

TEST_F(ValidateSolutionTest, InvalidWithoutContacts)
{
  scene_->setStateFeasibilityPredicate([](const moveit::core::RobotState&, bool) { return false; });
  ASSERT_NO_FATAL_FAILURE(adapt({ -0.30 }, { 0 }, *adapter_));
  expectMarkers({});
}

TEST_F(ValidateSolutionTest, DisabledContactPublisherStillRejectsCollision)
{
  auto options = rclcpp::NodeOptions().parameter_overrides({ rclcpp::Parameter("display_contacts_topic", "") });
  auto node = std::make_shared<rclcpp::Node>("adapter_disabled", "/moveit_validate_solution_disabled_test", options);
  subscriber_ = listener_->create_subscription<MarkerArray>(
      std::string(node->get_namespace()) + "/display_contacts", rclcpp::SystemDefaultsQoS(),
      [this](const MarkerArray::ConstSharedPtr& msg) { received_.push_back(*msg); });
  ASSERT_TRUE(waitFor([&node] { return node->count_subscribers("display_contacts") == 1; }, 5s))
      << "Disabled adapter's contact subscriber did not discover the target topic";
  auto adapter = loader_->createInstance<planning_interface::PlanningResponseAdapter>(
      "default_planning_response_adapters::ValidateSolution");
  adapter->initialize(node, "");
  EXPECT_EQ(node->count_publishers("display_contacts"), 0u);
  ASSERT_NO_FATAL_FAILURE(adapt({ -0.30, -0.08, -0.04 }, { 1, 2 }, *adapter));
  EXPECT_FALSE(waitFor([this] { return !received_.empty(); }, 100ms));
}

TEST_F(ValidateSolutionTest, MissingTrajectory)
{
  planning_interface::MotionPlanRequest request;
  request.group_name = "arm";
  planning_interface::MotionPlanResponse response;
  response.error_code.val = ErrorCode::SUCCESS;
  adapter_->adapt(scene_, request, response);
  EXPECT_EQ(response.error_code.val, ErrorCode::INVALID_MOTION_PLAN);
  EXPECT_FALSE(waitFor([this] { return !received_.empty(); }, 100ms));
}
}  // namespace
