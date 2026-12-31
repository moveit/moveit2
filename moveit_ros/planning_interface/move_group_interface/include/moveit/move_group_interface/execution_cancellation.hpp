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

#pragma once

#include <atomic>
#include <chrono>
#include <condition_variable>
#include <memory>
#include <mutex>
#include <optional>
#include <utility>

namespace moveit::planning_interface
{
/** One operation's cancellation state. Submission and cancellation are ordered under the same lock. */
class ExecutionCancellation
{
public:
  void cancel()
  {
    std::scoped_lock lock(mutex_);
    cancelled_ = true;
  }

  bool cancelled() const
  {
    return cancelled_.load();
  }

  /** Only use this for non-blocking request submission, never for a result wait. */
  template <typename Submit>
  bool submit(Submit&& submit_request)
  {
    std::scoped_lock lock(mutex_);
    if (cancelled_)
      return false;
    std::forward<Submit>(submit_request)();
    return true;
  }

private:
  std::mutex mutex_;
  std::atomic_bool cancelled_{ false };
};

namespace detail
{
/** Shared action callback state. Callbacks may outlive the waiting thread. */
template <typename GoalHandle, typename Result>
class CancellableActionState
{
public:
  using Handle = std::shared_ptr<GoalHandle>;

  // Return a late accepted handle to the caller for cancellation.
  Handle accepted(Handle handle)
  {
    std::scoped_lock lock(mutex_);
    if (!handle)
    {
      done_ = true;
      condition_.notify_all();
      return {};
    }
    if (abandoned_)
      return handle;
    handle_ = std::move(handle);
    return {};
  }

  void completed(Result result)
  {
    std::scoped_lock lock(mutex_);
    if (!abandoned_)
      result_ = std::move(result);
    done_ = true;
    handle_.reset();
    condition_.notify_all();
  }

  // Exactly one path claims an accepted handle on abandonment.
  Handle abandon()
  {
    std::scoped_lock lock(mutex_);
    abandoned_ = true;
    return std::exchange(handle_, {});
  }

  template <typename Ready>
  std::optional<Result> wait(const ExecutionCancellation& cancellation, Ready&& ready)
  {
    std::unique_lock lock(mutex_);
    while (!done_)
    {
      if (cancellation.cancelled())
        return {};
      // Never hold the state lock while querying middleware.
      lock.unlock();
      const bool available = ready();
      lock.lock();
      if (!available || cancellation.cancelled())
        return {};
      condition_.wait_for(lock, std::chrono::milliseconds(20), [this] { return done_; });
    }
    if (cancellation.cancelled())
      return {};
    return result_;
  }

private:
  std::mutex mutex_;
  std::condition_variable condition_;
  Handle handle_;
  std::optional<Result> result_;
  bool done_{ false };
  bool abandoned_{ false };
};
}  // namespace detail
}  // namespace moveit::planning_interface
