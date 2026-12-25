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

#include <gtest/gtest.h>
#include <moveit/collision_detection/collision_matrix.hpp>
#include <string>
#include <vector>

namespace
{
std::string linkName(std::size_t i)
{
  return "link_" + std::to_string(i);
}
}  // namespace

TEST(AllowedCollisionMatrix, UseDefaultEntry)
{
  collision_detection::AllowedCollisionMatrix acm;

  acm.setDefaultEntry("padding", true);

  collision_detection::AllowedCollision::Type type{};
  EXPECT_TRUE(acm.getAllowedCollision("padding", "link1", type));
  EXPECT_EQ(type, collision_detection::AllowedCollision::ALWAYS);

  type = collision_detection::AllowedCollision::NEVER;
  acm.getAllowedCollision("link1", "link2", type);
  EXPECT_EQ(type, collision_detection::AllowedCollision::NEVER);
}

TEST(AllowedCollisionMatrix, SpecificEntriesOverrideDefaults)
{
  collision_detection::AllowedCollisionMatrix acm;

  acm.setDefaultEntry("padding/1", true);
  acm.setEntry("padding/1", "padding/2", false);

  collision_detection::AllowedCollision::Type type{};
  EXPECT_TRUE(acm.getAllowedCollision("padding/1", "padding/2", type));
  EXPECT_EQ(type, collision_detection::AllowedCollision::NEVER);
}

// setEntry(name, allowed) for a name that is not yet in the matrix inserts into the outer map while iterating it.
// An insertion may rehash an unordered_map and invalidate all its iterators. Since the rehash only happens when the
// size crosses a bucket-count threshold, try many matrix sizes so that at least one of them crosses it.
TEST(AllowedCollisionMatrix, SetEntryNewNameAgainstAllExisting)
{
  for (std::size_t n = 2; n <= 20; ++n)
  {
    std::vector<std::string> names;
    names.reserve(n);
    for (std::size_t i = 0; i < n; ++i)
      names.push_back(linkName(i));
    collision_detection::AllowedCollisionMatrix acm(names, false);
    ASSERT_EQ(acm.getSize(), n);

    const std::string new_name = "new_link";
    acm.setEntry(new_name, true);

    ASSERT_EQ(acm.getSize(), n + 1) << "n = " << n;
    for (const auto& name : names)
    {
      collision_detection::AllowedCollision::Type type;
      ASSERT_TRUE(acm.getEntry(new_name, name, type)) << "n = " << n << ", name = " << name;
      EXPECT_EQ(type, collision_detection::AllowedCollision::ALWAYS) << "n = " << n << ", name = " << name;
      ASSERT_TRUE(acm.getEntry(name, new_name, type)) << "n = " << n << ", name = " << name;
      EXPECT_EQ(type, collision_detection::AllowedCollision::ALWAYS) << "n = " << n << ", name = " << name;
    }
  }
}

// Entries between the pre-existing names must not be touched by setEntry(name, allowed).
TEST(AllowedCollisionMatrix, SetEntryNameLeavesOtherEntriesUntouched)
{
  const std::vector<std::string> names = { "a", "b", "c" };
  collision_detection::AllowedCollisionMatrix acm(names, false);
  acm.setEntry("d", true);

  collision_detection::AllowedCollision::Type type;
  ASSERT_TRUE(acm.getEntry("a", "b", type));
  EXPECT_EQ(type, collision_detection::AllowedCollision::NEVER);
  ASSERT_TRUE(acm.getEntry("b", "c", type));
  EXPECT_EQ(type, collision_detection::AllowedCollision::NEVER);
}
