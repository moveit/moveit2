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

/* Tests that PlanningSceneDisplay::loadRobotModel() does not create a new PlanningSceneMonitor until
   clearRobotModel() has finished on the main loop. */

#include <atomic>
#include <chrono>
#include <condition_variable>
#include <future>
#include <mutex>
#include <stdexcept>
#include <thread>

#include <gtest/gtest.h>

#include <moveit/planning_scene_rviz_plugin/planning_scene_display.hpp>

namespace
{
using namespace std::chrono_literals;

constexpr auto TIMEOUT = 5s;

// Thrown from createPlanningSceneMonitor() so that loadRobotModel() stops before it needs a real monitor
struct MonitorCreated : std::runtime_error
{
  MonitorCreated() : std::runtime_error("createPlanningSceneMonitor() called")
  {
  }
};

// Exposes the reload sequence and records the order of clearRobotModel() and createPlanningSceneMonitor()
class TestDisplay : public moveit_rviz_plugin::PlanningSceneDisplay
{
public:
  TestDisplay() : PlanningSceneDisplay(/*listen_to_planning_scene=*/false, /*show_scene_robot=*/false)
  {
  }

  using PlanningSceneDisplay::executeMainLoopJobs;
  using PlanningSceneDisplay::loadRobotModel;

  // Wakes every thread in waitForAllMainLoopJobs(), as a spurious wakeup would
  void wakeMainLoopWaiters()
  {
    std::scoped_lock lock(main_loop_jobs_lock_);
    main_loop_jobs_empty_condition_.notify_all();
  }

  bool waitForQueuedMainLoopJob()
  {
    const auto deadline = std::chrono::steady_clock::now() + TIMEOUT;
    while (std::chrono::steady_clock::now() < deadline)
    {
      {
        std::scoped_lock lock(main_loop_jobs_lock_);
        if (!main_loop_jobs_.empty())
          return true;
      }
      std::this_thread::sleep_for(1ms);
    }
    return false;
  }

  bool waitForClearStarted()
  {
    std::unique_lock lock(mutex_);
    return cv_.wait_for(lock, TIMEOUT, [this] { return clear_started_; });
  }

  void finishClear()
  {
    {
      std::scoped_lock lock(mutex_);
      clear_may_finish_ = true;
    }
    cv_.notify_all();
  }

  std::atomic<bool> clear_finished{ false };
  std::atomic<bool> monitor_created{ false };
  std::atomic<bool> monitor_created_before_clear_finished{ false };

protected:
  // Blocks until the test calls finishClear(), to hold the clear job open on the main loop
  void clearRobotModel() override
  {
    std::unique_lock lock(mutex_);
    clear_started_ = true;
    cv_.notify_all();
    cv_.wait_for(lock, TIMEOUT, [this] { return clear_may_finish_; });
    clear_finished = true;
  }

  planning_scene_monitor::PlanningSceneMonitorPtr createPlanningSceneMonitor() override
  {
    monitor_created_before_clear_finished = !clear_finished;
    monitor_created = true;
    throw MonitorCreated();
  }

private:
  std::mutex mutex_;
  std::condition_variable cv_;
  bool clear_started_ = false;
  bool clear_may_finish_ = false;
};

// Runs loadRobotModel() on a separate thread, as the display's background job does
std::future<void> loadRobotModelAsync(TestDisplay& display)
{
  return std::async(std::launch::async, [&display] { display.loadRobotModel(); });
}
}  // namespace

// A wakeup of waitForAllMainLoopJobs() while the clear job runs, when the queue is already empty, must not let
// loadRobotModel() create the new monitor before the old one is cleared.
TEST(PlanningSceneDisplay, LoadRobotModelWaitsForClearToFinish)
{
  TestDisplay display;
  std::future<void> load = loadRobotModelAsync(display);

  ASSERT_TRUE(display.waitForQueuedMainLoopJob());
  // A future, not a std::thread: if an ASSERT below returns early, its destructor waits instead of terminating
  std::future<void> main_loop = std::async(std::launch::async, [&display] { display.executeMainLoopJobs(); });
  ASSERT_TRUE(display.waitForClearStarted());

  display.wakeMainLoopWaiters();
  std::this_thread::sleep_for(100ms);
  EXPECT_FALSE(display.monitor_created) << "loadRobotModel() created a monitor while clearRobotModel() was running";

  display.finishClear();
  main_loop.get();
  ASSERT_EQ(load.wait_for(TIMEOUT), std::future_status::ready);
  EXPECT_THROW(load.get(), MonitorCreated);
  EXPECT_TRUE(display.monitor_created);
  EXPECT_FALSE(display.monitor_created_before_clear_finished);
}

// If clearJobs() drops the queued clear job, loadRobotModel() must stop with an error instead of waiting forever
// or creating a monitor while the old one is still installed.
TEST(PlanningSceneDisplay, LoadRobotModelStopsWhenClearJobIsDropped)
{
  TestDisplay display;
  std::future<void> load = loadRobotModelAsync(display);

  ASSERT_TRUE(display.waitForQueuedMainLoopJob());
  display.clearJobs();

  const bool finished = load.wait_for(TIMEOUT) == std::future_status::ready;
  if (!finished)
  {
    // Release the waiter so the test can end; the queue is empty now
    display.wakeMainLoopWaiters();
    load.wait();
  }
  EXPECT_TRUE(finished) << "loadRobotModel() kept waiting after its clear job was dropped";
  EXPECT_ANY_THROW(load.get());
  EXPECT_FALSE(display.monitor_created);
}
