/*********************************************************************
 * Software License Agreement (BSD License)
 *
 *  Copyright (c) 2026, MoveIt Contributors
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
 *   * Neither the name of Willow Garage nor the names of its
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

#include <moveit/move_group_interface/execution_cancellation.hpp>

#include <gtest/gtest.h>
#include <future>

namespace moveit::planning_interface
{
using namespace std::chrono_literals;
using TestAction = detail::CancellableActionState<int, int>;

TEST(ExecutionCancellation, RejectsSubmissionAfterCancel)
{
  ExecutionCancellation cancellation;
  cancellation.cancel();
  EXPECT_FALSE(cancellation.submit([] { ADD_FAILURE() << "Cancelled work was submitted"; }));
}

TEST(ExecutionCancellation, OrdersCancellationAgainstSubmission)
{
  ExecutionCancellation cancellation;
  std::promise<void> entered, release;
  auto entered_future = entered.get_future();
  auto release_future = release.get_future();
  auto submit = std::async(std::launch::async, [&] {
    return cancellation.submit([&] {
      entered.set_value();
      release_future.wait();
    });
  });
  entered_future.wait();
  auto cancel = std::async(std::launch::async, [&] { cancellation.cancel(); });
  EXPECT_EQ(cancel.wait_for(20ms), std::future_status::timeout);
  release.set_value();
  EXPECT_TRUE(submit.get());
  cancel.get();
  EXPECT_FALSE(cancellation.submit([] { ADD_FAILURE() << "New work submitted"; }));
}

TEST(ExecutionCancellation, MissingResultDoesNotBlockCancelledWait)
{
  ExecutionCancellation cancellation;
  TestAction state;
  auto handle = std::make_shared<int>(42);
  EXPECT_FALSE(state.accepted(handle));
  auto result = std::async(std::launch::async, [&] { return state.wait(cancellation, [] { return true; }); });
  cancellation.cancel();
  EXPECT_EQ(result.wait_for(500ms), std::future_status::ready);
  EXPECT_FALSE(result.get());
  EXPECT_EQ(state.abandon(), handle);
  EXPECT_FALSE(state.abandon());
}

TEST(ExecutionCancellation, LateAcceptanceAfterAbandonmentIsCancelled)
{
  TestAction state;
  EXPECT_FALSE(state.abandon());
  auto handle = std::make_shared<int>(42);
  EXPECT_EQ(state.accepted(handle), handle);
  state.completed(1);
}

TEST(ExecutionCancellation, PreservesSuccessfulResultAndRejection)
{
  ExecutionCancellation cancellation;
  TestAction successful;
  successful.accepted(std::make_shared<int>(42));
  successful.completed(7);
  EXPECT_EQ(successful.wait(cancellation, [] { return true; }), std::optional<int>(7));
  EXPECT_FALSE(successful.abandon());

  TestAction rejected;
  rejected.accepted({});
  EXPECT_FALSE(rejected.wait(cancellation, [] { return true; }));

  TestAction lost_server;
  EXPECT_FALSE(lost_server.wait(cancellation, [] { return false; }));
}

TEST(ExecutionCancellation, CancelWinsOverQueuedCompletion)
{
  ExecutionCancellation cancellation;
  TestAction state;
  state.completed(7);
  cancellation.cancel();
  EXPECT_FALSE(state.wait(cancellation, [] { return true; }));
}
TEST(ExecutionCancellation, ReadyCallbackCanCompleteWithoutDeadlocking)
{
  ExecutionCancellation cancellation;
  TestAction state;
  EXPECT_TRUE(cancellation.submit([&] { state.accepted(std::make_shared<int>(42)); }));
  EXPECT_EQ(state.wait(cancellation,
                       [&] {
                         state.completed(7);
                         return true;
                       }),
            std::optional<int>(7));
}

TEST(ExecutionCancellation, CancelDuringReadinessCheckStopsWait)
{
  ExecutionCancellation cancellation;
  TestAction state;
  auto handle = std::make_shared<int>(42);
  EXPECT_FALSE(state.accepted(handle));
  EXPECT_FALSE(state.wait(cancellation, [&] {
    cancellation.cancel();
    return true;
  }));
  EXPECT_EQ(state.abandon(), handle);
}

TEST(ExecutionCancellation, PollsUntilResultOrServerLoss)
{
  ExecutionCancellation cancellation;
  TestAction state;
  int polls = 0;
  EXPECT_FALSE(state.wait(cancellation, [&] { return ++polls < 2; }));
  EXPECT_EQ(polls, 2);
}

}  // namespace moveit::planning_interface
