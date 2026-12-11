/*********************************************************************
 * Software License Agreement (BSD License)
 *
 *  Copyright (c) 2026, Adam Abid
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

#include <gtest/gtest.h>
#include <moveit/planning_scene/planning_scene.hpp>
#include <moveit/utils/robot_model_test_utils.hpp>
#include <moveit_setup_srdf_plugins/compute_default_collisions.hpp>

using moveit_setup::srdf_setup::computeDefaultCollisions;
using moveit_setup::srdf_setup::DisabledReason;

namespace
{
geometry_msgs::msg::Pose poseAt(double x, double z)
{
  geometry_msgs::msg::Pose pose;
  pose.position.x = x;
  pose.position.z = z;
  pose.orientation.w = 1.0;
  return pose;
}

// slider_link slides along x past a 0.1 m cube on base_link. Each of its 4 m long boxes reaches the cube only when
// the joint is on one side of zero (the default position), so there is no contact in the default state.
// spacer_link is only there so that base_link and slider_link are not adjacent.
planning_scene::PlanningScenePtr makeScene(bool collide_on_both_sides)
{
  moveit::core::RobotModelBuilder builder("slider", "base_link");
  builder.addChain("base_link->spacer_link", "fixed");
  builder.addChain("spacer_link->slider_link", "prismatic");
  builder.addCollisionBox("base_link", { 0.1, 0.1, 0.1 }, poseAt(0, 0));
  builder.addCollisionBox("spacer_link", { 0.1, 0.1, 0.1 }, poseAt(0, 5));
  builder.addCollisionBox("slider_link", { 4.0, 0.1, 0.1 }, poseAt(2.05000001, 0));
  if (collide_on_both_sides)
    builder.addCollisionBox("slider_link", { 4.0, 0.1, 0.1 }, poseAt(-2.05000001, 0));
  return std::make_shared<planning_scene::PlanningScene>(builder.build());
}

DisabledReason baseSliderReason(const planning_scene::PlanningScenePtr& scene, double min_collision_fraction)
{
  unsigned int progress = 0;
  auto link_pairs = computeDefaultCollisions(scene, &progress, false /* include_never_colliding */, 0 /* trials */,
                                             min_collision_fraction, false /* verbose */);
  return link_pairs.at({ "base_link", "slider_link" }).reason;
}
}  // namespace

TEST(DefaultCollisions, AlwaysInCollisionWithFullFraction)
{
  EXPECT_EQ(baseSliderReason(makeScene(true), 1.0), moveit_setup::srdf_setup::ALWAYS);
}

TEST(DefaultCollisions, FractionAppliesToEveryCall)
{
  // The pair collides in about half of all states
  const auto scene = makeScene(false);
  EXPECT_EQ(baseSliderReason(scene, 0.9), moveit_setup::srdf_setup::NOT_DISABLED);
  EXPECT_EQ(baseSliderReason(scene, 0.25), moveit_setup::srdf_setup::ALWAYS);
}

int main(int argc, char** argv)
{
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
