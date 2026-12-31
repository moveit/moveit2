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
 *   * Redistributions in binary form must reproduce the above copyright
 *     notice, this list of conditions and the following disclaimer in the
 *     documentation and/or other materials provided with the distribution.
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

#include <moveit/motion_planning_rviz_plugin/execution_job.hpp>

#include <gtest/gtest.h>

#include <condition_variable>
#include <chrono>
#include <future>
#include <mutex>
#include <memory>
#include <stdexcept>

namespace moveit_rviz_plugin
{
TEST(ExecutionJob, RejectsConcurrentJob)
{
  std::mutex mutex;
  std::condition_variable condition;
  bool release = false;
  bool second_job_ran = false;

  ExecutionJob execution;
  ASSERT_TRUE(execution.start(
      [&](ExecutionJob::Generation) {
        std::unique_lock<std::mutex> lock(mutex);
        condition.wait(lock, [&] { return release; });
      },
      [&] {
        {
          std::scoped_lock lock(mutex);
          release = true;
        }
        condition.notify_one();
      },
      [](ExecutionJob::Generation, const std::exception_ptr&) {}));

  EXPECT_FALSE(execution.start([&](ExecutionJob::Generation) { second_job_ran = true; }, [] {},
                               [](ExecutionJob::Generation, const std::exception_ptr&) {}));
  execution.cancelAndWait();
  EXPECT_FALSE(second_job_ran);
  EXPECT_FALSE(execution.active());
}

TEST(ExecutionJob, DestructionCancelsBeforeJoining)
{
  std::mutex mutex;
  std::condition_variable condition;
  bool canceled = false;
  bool worker_completed = false;

  {
    ExecutionJob execution;
    ASSERT_TRUE(execution.start(
        [&](ExecutionJob::Generation) {
          std::unique_lock<std::mutex> lock(mutex);
          condition.wait(lock, [&] { return canceled; });
          worker_completed = true;
        },
        [&] {
          {
            std::scoped_lock lock(mutex);
            canceled = true;
          }
          condition.notify_one();
        },
        [](ExecutionJob::Generation, const std::exception_ptr&) {}));
  }

  EXPECT_TRUE(canceled);
  EXPECT_TRUE(worker_completed);
}

TEST(ExecutionJob, CancelAndWaitInvalidatesCompletion)
{
  ExecutionJob execution;
  ExecutionJob::Generation generation = 0;
  ASSERT_TRUE(execution.start([&](ExecutionJob::Generation value) { generation = value; }, [] {},
                              [](ExecutionJob::Generation, const std::exception_ptr&) {}));

  execution.wait();
  ASSERT_TRUE(execution.isCurrent(generation));
  execution.cancelAndWait();
  EXPECT_FALSE(execution.isCurrent(generation));
}

TEST(ExecutionJob, NewJobInvalidatesPreviousCompletion)
{
  ExecutionJob execution;
  ExecutionJob::Generation first_generation = 0;
  ExecutionJob::Generation second_generation = 0;
  ASSERT_TRUE(execution.start([&](ExecutionJob::Generation value) { first_generation = value; }, [] {},
                              [](ExecutionJob::Generation, const std::exception_ptr&) {}));
  execution.wait();
  ASSERT_TRUE(execution.isCurrent(first_generation));

  ASSERT_TRUE(execution.start([&](ExecutionJob::Generation value) { second_generation = value; }, [] {},
                              [](ExecutionJob::Generation, const std::exception_ptr&) {}));
  execution.wait();

  EXPECT_FALSE(execution.isCurrent(first_generation));
  EXPECT_TRUE(execution.isCurrent(second_generation));
}

TEST(ExecutionJob, ReportsExceptionsAndAllowsRestart)
{
  ExecutionJob execution;
  ExecutionJob::Generation job_generation = 0;
  ExecutionJob::Generation exception_generation = 0;
  std::exception_ptr exception;

  ASSERT_TRUE(execution.start(
      [&](ExecutionJob::Generation generation) {
        job_generation = generation;
        throw std::runtime_error("execution failed");
      },
      [] {},
      [&](ExecutionJob::Generation generation, const std::exception_ptr& caught_exception) {
        exception_generation = generation;
        exception = caught_exception;
      }));
  execution.wait();

  EXPECT_FALSE(execution.active());
  EXPECT_EQ(job_generation, exception_generation);
  ASSERT_NE(exception, nullptr);
  EXPECT_THROW(std::rethrow_exception(exception), std::runtime_error);

  bool restarted_job_ran = false;
  ASSERT_TRUE(execution.start([&](ExecutionJob::Generation) { restarted_job_ran = true; }, [] {},
                              [](ExecutionJob::Generation, const std::exception_ptr&) {}));
  execution.wait();
  EXPECT_TRUE(restarted_job_ran);
}

TEST(ExecutionJob, ContainsExceptionHandlerFailures)
{
  ExecutionJob execution;
  ASSERT_TRUE(execution.start([](ExecutionJob::Generation) { throw std::runtime_error("execution failed"); }, [] {},
                              [](ExecutionJob::Generation, const std::exception_ptr&) {
                                throw std::runtime_error("reporting failed");
                              }));

  execution.wait();
  EXPECT_FALSE(execution.active());
}

TEST(ExecutionJob, CancelsActiveWorkerWithoutInvalidatingItsCompletion)
{
  using namespace std::chrono_literals;
  ExecutionJob execution;
  std::promise<void> entered, release;
  auto entered_future = entered.get_future();
  auto release_future = release.get_future();
  std::atomic_int cancel_calls{ 0 };
  ExecutionJob::Generation generation = 0;
  ASSERT_TRUE(execution.start(
      [&](ExecutionJob::Generation value) {
        generation = value;
        entered.set_value();
        release_future.wait();
      },
      [&] {
        if (++cancel_calls == 1)
          release.set_value();
      },
      {}));
  EXPECT_EQ(entered_future.wait_for(2s), std::future_status::ready);
  execution.cancel();
  execution.wait();
  EXPECT_EQ(cancel_calls.load(), 1);
  EXPECT_TRUE(execution.isCurrent(generation));
  EXPECT_FALSE(execution.active());
  execution.cancel();
  EXPECT_EQ(cancel_calls.load(), 1);
}

TEST(ExecutionJob, JoinsCompletedWorkerWhenStartingWithoutExplicitWait)
{
  using namespace std::chrono_literals;
  ExecutionJob execution;
  std::promise<void> first_done;
  auto done = first_done.get_future();
  ExecutionJob::Generation previous = 0, next = 0;
  ASSERT_TRUE(execution.start(
      [&](ExecutionJob::Generation value) {
        previous = value;
        first_done.set_value();
      },
      [] {}, {}));
  ASSERT_EQ(done.wait_for(2s), std::future_status::ready);
  const auto deadline = std::chrono::steady_clock::now() + 2s;
  while (execution.active() && std::chrono::steady_clock::now() < deadline)
    std::this_thread::yield();
  ASSERT_FALSE(execution.active());
  ASSERT_TRUE(execution.start([&](ExecutionJob::Generation value) { next = value; }, [] {}, {}));
  execution.wait();
  EXPECT_FALSE(execution.isCurrent(previous));
  EXPECT_TRUE(execution.isCurrent(next));
  EXPECT_NE(previous, next);
}

TEST(PlanningActivity, RejectsIdleStopAndExecutionWithoutPlan)
{
  PlanningActivity<std::shared_ptr<int>> activity;
  EXPECT_FALSE(activity.requestStop());
  EXPECT_FALSE(activity.begin(true));
  ASSERT_TRUE(activity.begin());
  ASSERT_TRUE(activity.requestStop());
  EXPECT_FALSE(activity.requestStop());
  activity.finish();
  EXPECT_FALSE(activity.requestStop());
  EXPECT_FALSE(activity.begin(true));
  EXPECT_TRUE(activity.begin());
}

TEST(PlanningActivity, RejectsPlanningUntilQueuedCompletionIsConsumed)
{
  PlanningActivity<std::shared_ptr<int>> activity;
  auto plan_a = std::make_shared<int>(1);
  auto plan_b = std::make_shared<int>(2);
  ASSERT_TRUE(activity.begin());
  EXPECT_FALSE(activity.begin());
  EXPECT_FALSE(activity.canExecute());
  activity.finish(plan_a);
  EXPECT_EQ(activity.plan(), plan_a);
  ASSERT_TRUE(activity.begin());
  EXPECT_FALSE(activity.begin(true));
  activity.finish(plan_b);
  EXPECT_EQ(activity.plan(), plan_b);
}

TEST(PlanningActivity, CancelAndReloadClearPlanAndRestoreControls)
{
  PlanningActivity<std::shared_ptr<int>> activity;
  ASSERT_TRUE(activity.begin());
  EXPECT_TRUE(activity.canStop());
  EXPECT_TRUE(activity.requestStop());
  EXPECT_FALSE(activity.canStop());
  activity.finish(std::make_shared<int>(1));
  EXPECT_FALSE(activity.canExecute());

  ASSERT_TRUE(activity.begin());
  activity.finish(std::make_shared<int>(2));
  ASSERT_TRUE(activity.canExecute());
  ASSERT_TRUE(activity.begin(true));
  EXPECT_FALSE(activity.canExecute());
  EXPECT_TRUE(activity.canStop());
  activity.reset();
  EXPECT_FALSE(activity.busy());
  EXPECT_FALSE(activity.canStop());
  EXPECT_FALSE(activity.canExecute());
  EXPECT_TRUE(activity.begin());
}
}  // namespace moveit_rviz_plugin
