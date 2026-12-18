/*******************************************************************************
 * BSD 3-Clause License
 *
 * Copyright (c) 2019, Los Alamos National Security, LLC
 * All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions are met:
 *
 * * Redistributions of source code must retain the above copyright notice, this
 *   list of conditions and the following disclaimer.
 *
 * * Redistributions in binary form must reproduce the above copyright notice,
 *   this list of conditions and the following disclaimer in the documentation
 *   and/or other materials provided with the distribution.
 *
 * * Neither the name of the copyright holder nor the names of its
 *   contributors may be used to endorse or promote products derived from
 *   this software without specific prior written permission.
 *
 * THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
 * AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
 * IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
 * ARE
 * DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE LIABLE
 * FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL
 * DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR
 * SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER
 * CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY,
 * OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE
 * OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
 *******************************************************************************/

/*      Title       : servo_node.cpp
 *      Project     : moveit_servo
 *      Created     : 12/31/2018
 *      Author      : Andy Zelenak, V Mohammed Ibrahim
 *
 */

#if __has_include(<realtime_tools/realtime_helpers.hpp>)
#include <cstdint>
#include <realtime_tools/realtime_helpers.hpp>
#else
#include <realtime_tools/thread_priority.hpp>
#endif

#include <algorithm>
#include <moveit/utils/logger.hpp>
#include <moveit_servo/servo_node.hpp>

namespace moveit_servo
{

namespace
{
// This function is used to convert times in case planning_scene_monitor uses RCL_SYSTEM_TIME
rclcpp::Time convertClockType(const rclcpp::Time& time, rcl_clock_type_t new_clock_type)
{
  if (time.get_clock_type() != new_clock_type)
  {
    return rclcpp::Time(time.nanoseconds(), new_clock_type);
  }
  return time;
}

// A command's age is measured from the earlier of its header stamp and its receipt time, so a stamp
// ahead of this node's clock (e.g. sender clock skew) cannot keep a command active past the timeout.
bool isCommandStale(const rclcpp::Time& now, const builtin_interfaces::msg::Time& stamp,
                    const rclcpp::Time& receipt_time, double timeout)
{
  // Interpret the stamp on the receipt time's clock, so both are compared on the same clock source
  const rclcpp::Time stamp_time(stamp, receipt_time.get_clock_type());
  const int64_t effective_stamp_ns = std::min(stamp_time.nanoseconds(), receipt_time.nanoseconds());
  return (now.nanoseconds() - effective_stamp_ns) >= rclcpp::Duration::from_seconds(timeout).nanoseconds();
}

// rclcpp::Time cannot represent negative stamps (its constructor throws), so such commands are ignored
bool hasNegativeStamp(const rclcpp::Node::SharedPtr& node, const builtin_interfaces::msg::Time& stamp)
{
  if (stamp.sec < 0)
  {
    RCLCPP_WARN_THROTTLE(node->get_logger(), *node->get_clock(), 5000,
                         "Ignoring command with negative header stamp (sec = %d).", stamp.sec);
    return true;
  }
  return false;
}

void warnIfStampAhead(const rclcpp::Node::SharedPtr& node, const builtin_interfaces::msg::Time& stamp,
                      const rclcpp::Time& receipt_time, double timeout)
{
  const rclcpp::Time stamp_time(stamp, receipt_time.get_clock_type());
  const double ahead_s = static_cast<double>(stamp_time.nanoseconds() - receipt_time.nanoseconds()) * 1e-9;
  if (ahead_s > timeout)
  {
    RCLCPP_WARN_THROTTLE(node->get_logger(), *node->get_clock(), 5000,
                         "Command stamp is %.3f s ahead of this node's clock; using receipt time to expire it. "
                         "Check clock synchronization with the command publisher.",
                         ahead_s);
  }
}
}  // namespace

rclcpp::node_interfaces::NodeBaseInterface::SharedPtr ServoNode::get_node_base_interface()
{
  return node_->get_node_base_interface();
}

ServoNode::~ServoNode()
{
  stop_servo_ = true;
  if (servo_loop_thread_.joinable())
    servo_loop_thread_.join();
}

ServoNode::ServoNode(const rclcpp::NodeOptions& options)
  : node_{ std::make_shared<rclcpp::Node>("servo_node", options) }
  , stop_servo_{ false }
  , servo_paused_{ false }
  , new_joint_jog_msg_{ false }
  , new_twist_msg_{ false }
  , new_pose_msg_{ false }
{
  moveit::setNodeLoggerName(node_->get_name());

  // Configure SCHED_FIFO and priority
  if (realtime_tools::configure_sched_fifo(servo_params_.thread_priority))
  {
    RCLCPP_INFO_STREAM(node_->get_logger(), "Enabled SCHED_FIFO and higher thread priority.");
  }
  else
  {
    RCLCPP_WARN_STREAM(node_->get_logger(), "Could not enable FIFO RT scheduling policy. Continuing with the default.");
  }

  // Check if a realtime kernel is available
  if (!realtime_tools::has_realtime_kernel())
  {
    RCLCPP_WARN_STREAM(node_->get_logger(), "Realtime kernel is recommended for better performance.");
  }

  std::shared_ptr<servo::ParamListener> servo_param_listener =
      std::make_shared<servo::ParamListener>(node_, "moveit_servo");

  // Create Servo instance
  planning_scene_monitor_ = createPlanningSceneMonitor(node_, servo_param_listener->get_params());
  servo_ = std::make_unique<Servo>(node_, servo_param_listener, planning_scene_monitor_);

  servo_params_ = servo_->getParams();

  // Create subscriber for jointjog
  joint_jog_subscriber_ = node_->create_subscription<control_msgs::msg::JointJog>(
      servo_params_.joint_command_in_topic, rclcpp::SystemDefaultsQoS(),
      [this](const control_msgs::msg::JointJog::ConstSharedPtr& msg) { return jointJogCallback(msg); });

  // Create subscriber for twist
  twist_subscriber_ = node_->create_subscription<geometry_msgs::msg::TwistStamped>(
      servo_params_.cartesian_command_in_topic, rclcpp::SystemDefaultsQoS(),
      [this](const geometry_msgs::msg::TwistStamped::ConstSharedPtr& msg) { return twistCallback(msg); });

  // Create subscriber for pose
  pose_subscriber_ = node_->create_subscription<geometry_msgs::msg::PoseStamped>(
      servo_params_.pose_command_in_topic, rclcpp::SystemDefaultsQoS(),
      [this](const geometry_msgs::msg::PoseStamped::ConstSharedPtr& msg) { return poseCallback(msg); });

  if (servo_params_.command_out_type == "trajectory_msgs/JointTrajectory")
  {
    trajectory_publisher_ = node_->create_publisher<trajectory_msgs::msg::JointTrajectory>(
        servo_params_.command_out_topic, rclcpp::SystemDefaultsQoS());
  }
  else if (servo_params_.command_out_type == "std_msgs/Float64MultiArray")
  {
    multi_array_publisher_ = node_->create_publisher<std_msgs::msg::Float64MultiArray>(servo_params_.command_out_topic,
                                                                                       rclcpp::SystemDefaultsQoS());
  }
  // Create status publisher
  status_publisher_ =
      node_->create_publisher<moveit_msgs::msg::ServoStatus>(servo_params_.status_topic, rclcpp::SystemDefaultsQoS());

  // Create service to enable switching command type
  switch_command_type_ = node_->create_service<moveit_msgs::srv::ServoCommandType>(
      "~/switch_command_type", [this](const std::shared_ptr<moveit_msgs::srv::ServoCommandType::Request>& request,
                                      const std::shared_ptr<moveit_msgs::srv::ServoCommandType::Response>& response) {
        return switchCommandType(request, response);
      });

  // Create service to pause/unpause servoing
  pause_servo_ = node_->create_service<std_srvs::srv::SetBool>(
      "~/pause_servo", [this](const std::shared_ptr<std_srvs::srv::SetBool::Request>& request,
                              const std::shared_ptr<std_srvs::srv::SetBool::Response>& response) {
        return pauseServo(request, response);
      });

  // Start the servoing loop
  servo_loop_thread_ = std::thread(&ServoNode::servoLoop, this);
}

void ServoNode::pauseServo(const std::shared_ptr<std_srvs::srv::SetBool::Request>& request,
                           const std::shared_ptr<std_srvs::srv::SetBool::Response>& response)
{
  if (servo_paused_ == request->data)
  {
    std::string message = "Requested pause state is already active.";
    RCLCPP_INFO(node_->get_logger(), "%s", message.c_str());
    response->success = true;
    response->message = message;
    return;
  }
  std::lock_guard<std::mutex> lock_guard(lock_);
  servo_paused_ = request->data;
  response->success = (servo_paused_ == request->data);
  if (servo_paused_)
  {
    servo_->setCollisionChecking(false);
    response->message = "Servoing disabled";
  }
  else
  {
    // Reset the smoothing plugin with the robot's current state in case the robot moved between pausing and unpausing.
    last_commanded_state_ = servo_->getCurrentRobotState(true /* block for current robot state */);
    servo_->resetSmoothing(last_commanded_state_);

    // clear out the command rolling window and reset last commanded state to be the current state
    joint_cmd_rolling_window_.clear();

    // reactivate collision checking
    servo_->setCollisionChecking(true);
    response->message = "Servoing enabled";
  }
}

void ServoNode::switchCommandType(const std::shared_ptr<moveit_msgs::srv::ServoCommandType::Request>& request,
                                  const std::shared_ptr<moveit_msgs::srv::ServoCommandType::Response>& response)
{
  const bool is_valid = (request->command_type >= static_cast<int8_t>(CommandType::MIN)) &&
                        (request->command_type <= static_cast<int8_t>(CommandType::MAX));
  if (is_valid)
  {
    servo_->setCommandType(static_cast<CommandType>(request->command_type));
  }
  else
  {
    RCLCPP_WARN_STREAM(node_->get_logger(), "Unknown command type " << request->command_type << " requested");
  }
  response->success = (request->command_type == static_cast<int8_t>(servo_->getCommandType()));
}

void ServoNode::jointJogCallback(const control_msgs::msg::JointJog::ConstSharedPtr& msg)
{
  if (hasNegativeStamp(node_, msg->header.stamp))
  {
    return;
  }
  const rclcpp::Time receipt_time = node_->now();
  warnIfStampAhead(node_, msg->header.stamp, receipt_time, servo_params_.incoming_command_timeout);
  // Update the message, its receipt time and the flag together, so servoLoop never sees a mix of old and new
  const std::lock_guard<std::mutex> lock_guard(lock_);
  latest_joint_jog_ = *msg;
  latest_joint_jog_receipt_time_ = receipt_time;
  new_joint_jog_msg_ = true;
}

void ServoNode::twistCallback(const geometry_msgs::msg::TwistStamped::ConstSharedPtr& msg)
{
  if (hasNegativeStamp(node_, msg->header.stamp))
  {
    return;
  }
  const rclcpp::Time receipt_time = node_->now();
  warnIfStampAhead(node_, msg->header.stamp, receipt_time, servo_params_.incoming_command_timeout);
  // Update the message, its receipt time and the flag together, so servoLoop never sees a mix of old and new
  const std::lock_guard<std::mutex> lock_guard(lock_);
  latest_twist_ = *msg;
  latest_twist_receipt_time_ = receipt_time;
  new_twist_msg_ = true;
}

void ServoNode::poseCallback(const geometry_msgs::msg::PoseStamped::ConstSharedPtr& msg)
{
  if (hasNegativeStamp(node_, msg->header.stamp))
  {
    return;
  }
  const rclcpp::Time receipt_time = node_->now();
  warnIfStampAhead(node_, msg->header.stamp, receipt_time, servo_params_.incoming_command_timeout);
  // Update the message, its receipt time and the flag together, so servoLoop never sees a mix of old and new
  const std::lock_guard<std::mutex> lock_guard(lock_);
  latest_pose_ = *msg;
  latest_pose_receipt_time_ = receipt_time;
  new_pose_msg_ = true;
}

std::optional<KinematicState> ServoNode::processJointJogCommand(const moveit::core::RobotStatePtr& robot_state)
{
  std::optional<KinematicState> next_joint_state = std::nullopt;
  // Reject any other command types that had arrived simultaneously.
  new_twist_msg_ = new_pose_msg_ = false;

  if (!latest_joint_jog_.displacements.empty())
  {
    RCLCPP_WARN(node_->get_logger(), "Joint jog command displacements field is not yet supported, ignoring.");
    latest_joint_jog_.displacements.clear();  // Only warn once per message.
  }

  const bool command_stale = isCommandStale(node_->now(), latest_joint_jog_.header.stamp,
                                            latest_joint_jog_receipt_time_, servo_params_.incoming_command_timeout);
  if (!command_stale)
  {
    JointJogCommand command{ latest_joint_jog_.joint_names, latest_joint_jog_.velocities };
    next_joint_state = servo_->getNextJointState(robot_state, command);
    // If the command failed, stop trying to process this message
    if (servo_->getStatus() == StatusCode::INVALID)
    {
      new_joint_jog_msg_ = false;
    }
  }
  else
  {
    auto result = servo_->smoothHalt(last_commanded_state_);
    new_joint_jog_msg_ = !result.first;
    if (new_joint_jog_msg_)
    {
      next_joint_state = result.second;
      RCLCPP_DEBUG_STREAM(node_->get_logger(), "Joint jog command timed out. Halting to a stop.");
    }
  }

  return next_joint_state;
}

std::optional<KinematicState> ServoNode::processTwistCommand(const moveit::core::RobotStatePtr& robot_state)
{
  std::optional<KinematicState> next_joint_state = std::nullopt;

  // Mark latest twist command as processed.
  // Reject any other command types that had arrived simultaneously.
  new_joint_jog_msg_ = new_pose_msg_ = false;

  const bool command_stale = isCommandStale(node_->now(), latest_twist_.header.stamp, latest_twist_receipt_time_,
                                            servo_params_.incoming_command_timeout);
  if (!command_stale)
  {
    const Eigen::Vector<double, 6> velocities{ latest_twist_.twist.linear.x,  latest_twist_.twist.linear.y,
                                               latest_twist_.twist.linear.z,  latest_twist_.twist.angular.x,
                                               latest_twist_.twist.angular.y, latest_twist_.twist.angular.z };
    const TwistCommand command{ latest_twist_.header.frame_id, velocities };
    next_joint_state = servo_->getNextJointState(robot_state, command);
    if (servo_->getStatus() == StatusCode::INVALID)
    {
      new_twist_msg_ = false;
    }
  }
  else
  {
    auto result = servo_->smoothHalt(last_commanded_state_);
    new_twist_msg_ = !result.first;
    if (new_twist_msg_)
    {
      next_joint_state = result.second;
      RCLCPP_DEBUG_STREAM(node_->get_logger(), "Twist command timed out. Halting to a stop.");
    }
  }

  return next_joint_state;
}

std::optional<KinematicState> ServoNode::processPoseCommand(const moveit::core::RobotStatePtr& robot_state)
{
  std::optional<KinematicState> next_joint_state = std::nullopt;

  // Mark latest pose command as processed.
  // Reject any other command types that had arrived simultaneously.
  new_joint_jog_msg_ = new_twist_msg_ = false;

  const bool command_stale = isCommandStale(node_->now(), latest_pose_.header.stamp, latest_pose_receipt_time_,
                                            servo_params_.incoming_command_timeout);
  if (!command_stale)
  {
    const PoseCommand command = poseFromPoseStamped(latest_pose_);
    next_joint_state = servo_->getNextJointState(robot_state, command);
    if (servo_->getStatus() == StatusCode::INVALID)
    {
      new_pose_msg_ = false;
    }
  }
  else
  {
    auto result = servo_->smoothHalt(last_commanded_state_);
    new_pose_msg_ = !result.first;
    if (new_pose_msg_)
    {
      next_joint_state = result.second;
      RCLCPP_DEBUG_STREAM(node_->get_logger(), "Pose command timed out. Halting to a stop.");
    }
  }

  return next_joint_state;
}

void ServoNode::servoLoop()
{
  moveit_msgs::msg::ServoStatus status_msg;
  std::optional<KinematicState> next_joint_state = std::nullopt;
  rclcpp::WallRate servo_frequency(1 / servo_params_.publish_period);

  const auto servo_node_start = node_->now();

  // convert_clock_type() is used in case planning_scene_monitor uses RCL_SYSTEM_TIME
  // while Servo uses RCL_ROS_TIME
  while (servo_node_start >
         convertClockType(planning_scene_monitor_->getLastUpdateTime(), servo_node_start.get_clock_type()))
  {
    RCLCPP_INFO(node_->get_logger(), "Waiting for planning scene monitor to receive robot state update.");
    rclcpp::sleep_for(std::chrono::seconds(1));
  }
  {
    RCLCPP_INFO(node_->get_logger(), "Waiting to receive robot state update.");
    rclcpp::sleep_for(std::chrono::seconds(1));
  }
  KinematicState current_state = servo_->getCurrentRobotState(true /* block for current robot state */);
  last_commanded_state_ = current_state;
  // Ensure the filter is up to date
  servo_->resetSmoothing(current_state);

  // Get the robot state and joint model group info.
  moveit::core::RobotStatePtr robot_state = planning_scene_monitor_->getStateMonitor()->getCurrentState();
  const moveit::core::JointModelGroup* joint_model_group =
      robot_state->getJointModelGroup(servo_params_.move_group_name);

  while (rclcpp::ok() && !stop_servo_)
  {
    // Skip processing if servoing is disabled.
    if (servo_paused_)
    {
      servo_->resetSmoothing(current_state);
      servo_frequency.sleep();
      continue;
    }

    {  // scope for mutex-protected operations
      std::lock_guard<std::mutex> lock_guard(lock_);
      const bool use_trajectory = servo_params_.command_out_type == "trajectory_msgs/JointTrajectory";
      const auto cur_time = node_->now();

      if (use_trajectory && !joint_cmd_rolling_window_.empty() && joint_cmd_rolling_window_.back().time_stamp > cur_time)
      {
        current_state = joint_cmd_rolling_window_.back();
      }
      else
      {
        // if all joint_cmd_rolling_window_ is empty or all commands in it are outdated, use current robot state
        joint_cmd_rolling_window_.clear();
        current_state = servo_->getCurrentRobotState(false /* block for current robot state */);
        current_state.velocities *= 0.0;
      }

      // update robot state values
      robot_state->setJointGroupPositions(joint_model_group, current_state.positions);
      robot_state->setJointGroupVelocities(joint_model_group, current_state.velocities);

      next_joint_state = std::nullopt;
      const CommandType expected_type = servo_->getCommandType();

      if (expected_type == CommandType::JOINT_JOG && new_joint_jog_msg_)
      {
        next_joint_state = processJointJogCommand(robot_state);
      }
      else if (expected_type == CommandType::TWIST && new_twist_msg_)
      {
        next_joint_state = processTwistCommand(robot_state);
      }
      else if (expected_type == CommandType::POSE && new_pose_msg_)
      {
        next_joint_state = processPoseCommand(robot_state);
      }
      else if (new_joint_jog_msg_ || new_twist_msg_ || new_pose_msg_)
      {
        new_joint_jog_msg_ = new_twist_msg_ = new_pose_msg_ = false;
        RCLCPP_WARN_STREAM(node_->get_logger(), "Command type has not been set, cannot accept input");
      }

      if (next_joint_state && (servo_->getStatus() != StatusCode::INVALID) &&
          (servo_->getStatus() != StatusCode::HALT_FOR_COLLISION))
      {
        if (use_trajectory)
        {
          auto& next_joint_state_value = next_joint_state.value();
          updateSlidingWindow(next_joint_state_value, joint_cmd_rolling_window_, servo_params_.max_expected_latency,
                              cur_time);
          if (const auto msg = composeTrajectoryMessage(servo_params_, joint_cmd_rolling_window_))
          {
            trajectory_publisher_->publish(msg.value());
          }
        }
        else
        {
          multi_array_publisher_->publish(composeMultiArrayMessage(servo_->getParams(), next_joint_state.value()));
        }
        last_commanded_state_ = next_joint_state.value();
      }
      else
      {
        // if no new command was created, use current robot state
        last_commanded_state_ = current_state = servo_->getCurrentRobotState(false);
        updateSlidingWindow(current_state, joint_cmd_rolling_window_, servo_params_.max_expected_latency, cur_time);
        servo_->resetSmoothing(current_state);
      }

      status_msg.code = static_cast<int8_t>(servo_->getStatus());
      status_msg.message = servo_->getStatusMessage();
      status_publisher_->publish(status_msg);
    }

    servo_frequency.sleep();
  }
}

}  // namespace moveit_servo

#include "rclcpp_components/register_node_macro.hpp"
RCLCPP_COMPONENTS_REGISTER_NODE(moveit_servo::ServoNode)
