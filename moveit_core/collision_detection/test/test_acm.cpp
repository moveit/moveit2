/*********************************************************************
 * Software License Agreement (BSD License)
 *
 *  Copyright (c) 2018, isys vision.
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
 *   * Neither the name of isys vision nor the names of its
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

/* Author: Hugo Laloge */

#include <vector>

#include <gtest/gtest.h>
#include <moveit/collision_detection/collision_matrix.hpp>
#include <moveit_msgs/msg/allowed_collision_matrix.hpp>

TEST(AllowedCollisionMatrix, getAllEntryNames)
{
  using namespace collision_detection;

  collision_detection::AllowedCollisionMatrix acm;
  acm.setEntry("link1", "link2", true);
  acm.setDefaultEntry("tool", true);

  std::vector<std::string> names;
  acm.getAllEntryNames(names);

  EXPECT_EQ(names, std::vector<std::string>({ "link1", "link2", "tool" }));
}

TEST(AllowedCollisionMatrix, getMessage)
{
  using namespace collision_detection;

  collision_detection::AllowedCollisionMatrix acm;
  acm.setEntry("link1", "link2", true);
  acm.setDefaultEntry("tool", true);

  moveit_msgs::msg::AllowedCollisionMatrix msg;
  acm.getMessage(msg);

  EXPECT_EQ(msg.entry_names, std::vector<std::string>({ "link1", "link2", "tool" }));
  ASSERT_GE(msg.entry_values.size(), 2);
  ASSERT_GE(msg.entry_values[0].enabled.size(), 2);
  ASSERT_GE(msg.entry_values[1].enabled.size(), 2);
  EXPECT_TRUE(msg.entry_values[0].enabled[1]);
  EXPECT_TRUE(msg.entry_values[1].enabled[0]);

  EXPECT_EQ(msg.default_entry_names, std::vector<std::string>({ "tool" }));
  EXPECT_EQ(msg.default_entry_values, std::vector<bool>({ true }));
}

TEST(AllowedCollisionMatrix, toAndfromMessage)
{
  using namespace collision_detection;

  collision_detection::AllowedCollisionMatrix acm1;
  acm1.setEntry("link1", "link2", true);
  acm1.setDefaultEntry("tool", true);

  moveit_msgs::msg::AllowedCollisionMatrix msg;
  acm1.getMessage(msg);

  collision_detection::AllowedCollisionMatrix acm2{ msg };

  AllowedCollision::Type type1, type2;
  ASSERT_TRUE(acm1.getDefaultEntry("tool", type1) && acm2.getDefaultEntry("tool", type2));
  EXPECT_EQ(type1, type2);

  ASSERT_TRUE(acm1.getAllowedCollision("link1", "tool", type1) && acm2.getAllowedCollision("link1", "tool", type2));
  EXPECT_EQ(type1, type2);
}
