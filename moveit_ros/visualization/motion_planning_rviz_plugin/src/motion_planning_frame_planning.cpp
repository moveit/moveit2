/*********************************************************************
 * Software License Agreement (BSD License)
 *
 *  Copyright (c) 2012, Willow Garage, Inc.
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

/* Author: Ioan Sucan */

#include <moveit/motion_planning_rviz_plugin/motion_planning_frame.hpp>
#include <moveit/motion_planning_rviz_plugin/motion_planning_display.hpp>
#include <moveit/robot_state/robot_state.hpp>

#include <moveit/kinematic_constraints/utils.hpp>
#include <moveit/robot_state/conversions.hpp>

#include <std_srvs/srv/empty.hpp>
#include <moveit_msgs/msg/robot_state.hpp>
#include <tf2_eigen/tf2_eigen.hpp>
#include <moveit/trajectory_processing/time_optimal_trajectory_generation.hpp>

#include "ui_motion_planning_rviz_plugin_frame.h"

namespace moveit_rviz_plugin
{

namespace
{
void requestCancellation(const moveit::planning_interface::MoveGroupInterfacePtr& move_group,
                         moveit::planning_interface::ExecutionCancellation& cancellation, bool stop_motion,
                         const rclcpp::Logger& logger)
{
  cancellation.cancel();
  if (stop_motion)
  {
    try
    {
      move_group->stop();
    }
    catch (const std::exception& error)
    {
      RCLCPP_ERROR(logger, "Unable to publish stop request: %s", error.what());
    }
  }
}
}  // namespace

void MotionPlanningFrame::updateExecutionControls()
{
  ui_->plan_button->setEnabled(!planning_activity_.busy());
  ui_->plan_and_execute_button->setEnabled(!planning_activity_.busy());
  ui_->execute_button->setEnabled(planning_activity_.canExecute());
  ui_->stop_button->setEnabled(planning_activity_.canStop());
}

void MotionPlanningFrame::planButtonClicked()
{
  startPlanning(false);
}

void MotionPlanningFrame::planAndExecuteButtonClicked()
{
  startPlanning(true);
}

void MotionPlanningFrame::executeButtonClicked()
{
  if (!move_group_ || planned_move_group_ != move_group_ || !planning_activity_.canExecute() || execution_job_.active())
    return;

  auto move_group = move_group_;
  auto plan = planning_activity_.plan();
  auto cancellation = std::make_shared<moveit::planning_interface::ExecutionCancellation>();
  if (!planning_activity_.begin(true))
    return;
  planned_move_group_.reset();
  updateExecutionControls();
  try
  {
    if (execution_job_.start(
            [this, move_group, plan, cancellation](ExecutionJob::Generation generation) {
              const bool success =
                  move_group->executeCancelable(*plan, *cancellation) == moveit::core::MoveItErrorCode::SUCCESS;
              queueFinishedOperation(success, true, generation, move_group);
            },
            [move_group, cancellation, logger = logger_] {
              requestCancellation(move_group, *cancellation, true, logger);
            },
            [this, move_group](ExecutionJob::Generation generation, const std::exception_ptr& exception) {
              queueFailedOperation(true, generation, move_group, exception);
            }))
      return;
  }
  catch (const std::exception& error)
  {
    RCLCPP_ERROR(logger_, "Failed to start execution: %s", error.what());
  }
  planning_activity_.reset();
  updateExecutionControls();
  ui_->result_label->setText("Failed");
}

void MotionPlanningFrame::startPlanning(bool execute)
{
  if (!move_group_ || planning_activity_.busy() || execution_job_.active())
    return;

  publishSceneIfNeeded();
  configureForPlanning();
  planning_display_->rememberPreviousStartState();
  if (execute)
    move_group_->setStartStateToCurrentState();

  auto move_group = move_group_;
  const bool use_cartesian_path = ui_->use_cartesian_path->isEnabled() && ui_->use_cartesian_path->checkState();
  moveit::core::RobotStateConstPtr cartesian_goal;
  if (use_cartesian_path)
    cartesian_goal = std::make_shared<moveit::core::RobotState>(*planning_display_->getQueryGoalState());
  const double velocity_scaling_factor = ui_->velocity_scaling_factor->value();
  const double acceleration_scaling_factor = ui_->acceleration_scaling_factor->value();
  auto cancellation = std::make_shared<moveit::planning_interface::ExecutionCancellation>();

  if (!planning_activity_.begin())
    return;
  planned_move_group_.reset();
  updateExecutionControls();
  if (!execute)
    ui_->result_label->setText("Planning...");

  try
  {
    if (execution_job_.start(
            [this, move_group, use_cartesian_path, cartesian_goal, velocity_scaling_factor, acceleration_scaling_factor,
             cancellation, execute](ExecutionJob::Generation generation) {
              moveit::planning_interface::MoveGroupInterface::PlanPtr plan;
              bool success = false;
              if (use_cartesian_path)
              {
                plan = computeCartesianPlan(move_group, *cartesian_goal, velocity_scaling_factor,
                                            acceleration_scaling_factor, *cancellation);
                success = static_cast<bool>(plan);
                if (success && execute)
                {
                  success =
                      move_group->executeCancelable(*plan, *cancellation) == moveit::core::MoveItErrorCode::SUCCESS;
                }
              }
              else if (execute)
              {
                success = move_group->moveCancelable(*cancellation) == moveit::core::MoveItErrorCode::SUCCESS;
              }
              else
              {
                plan = std::make_shared<moveit::planning_interface::MoveGroupInterface::Plan>();
                success = move_group->planCancelable(*plan, *cancellation) == moveit::core::MoveItErrorCode::SUCCESS;
              }
              queueFinishedOperation(success, execute, generation, move_group, plan);
            },
            [move_group, cancellation, execute, logger = logger_] {
              requestCancellation(move_group, *cancellation, execute, logger);
            },
            [this, execute, move_group](ExecutionJob::Generation generation, const std::exception_ptr& exception) {
              queueFailedOperation(execute, generation, move_group, exception);
            }))
      return;
  }
  catch (const std::exception& error)
  {
    RCLCPP_ERROR(logger_, "Failed to start planning: %s", error.what());
  }
  planning_activity_.reset();
  updateExecutionControls();
  ui_->result_label->setText("Failed");
}

void MotionPlanningFrame::stopButtonClicked()
{
  if (planning_activity_.requestStop())
  {
    updateExecutionControls();
    execution_job_.cancel();
  }
  else if (!planning_activity_.busy() && move_group_)
  {
    auto move_group = move_group_;
    planning_display_->addBackgroundJob([move_group] { move_group->stop(); }, "stop");
  }
}

void MotionPlanningFrame::allowReplanningToggled(bool checked)
{
  if (move_group_)
    move_group_->allowReplanning(checked);
}

void MotionPlanningFrame::allowLookingToggled(bool checked)
{
  if (move_group_)
    move_group_->allowLooking(checked);
}

void MotionPlanningFrame::pathConstraintsIndexChanged(int index)
{
  if (move_group_)
  {
    if (index > 0)
    {
      std::string c = ui_->path_constraints_combo_box->itemText(index).toStdString();
      if (!move_group_->setPathConstraints(c))
      {
        RCLCPP_WARN_STREAM(logger_, "Unable to set the path constraints: " << c);
      }
    }
    else
    {
      move_group_->clearPathConstraints();
    }
  }
}

void MotionPlanningFrame::onClearOctomapClicked()
{
  auto req = std::make_shared<std_srvs::srv::Empty::Request>();
  auto result = clear_octomap_service_client_->async_send_request(req);

  if (result.wait_for(std::chrono::seconds(0)) != std::future_status::ready)
  {
    RCLCPP_ERROR(logger_, "Failed to call clear_octomap_service");
  }
  ui_->clear_octomap_button->setEnabled(false);
}

moveit::planning_interface::MoveGroupInterface::PlanPtr
MotionPlanningFrame::computeCartesianPlan(const moveit::planning_interface::MoveGroupInterfacePtr& move_group,
                                          const moveit::core::RobotState& goal, double velocity_scaling_factor,
                                          double acceleration_scaling_factor,
                                          moveit::planning_interface::ExecutionCancellation& cancellation)
{
  if (cancellation.cancelled())
    return {};
  rclcpp::Time start = rclcpp::Clock().now();
  std::vector<geometry_msgs::msg::Pose> waypoints;
  const std::string& link_name = move_group->getEndEffectorLink();
  const moveit::core::LinkModel* link = move_group->getRobotModel()->getLinkModel(link_name);
  if (!link)
  {
    RCLCPP_ERROR_STREAM(logger_, "Failed to determine unique end-effector link: " << link_name);
    return {};
  }
  waypoints.push_back(tf2::toMsg(goal.getGlobalLinkTransform(link)));

  // setup default params
  double cart_step_size = 0.01;
  bool avoid_collisions = true;

  // compute trajectory
  moveit_msgs::msg::RobotTrajectory trajectory;
  moveit_msgs::msg::RobotState start_state;
  double fraction = move_group->computeCartesianPathCancelable(waypoints, cart_step_size, trajectory, start_state,
                                                               avoid_collisions, cancellation);

  if (fraction >= 1.0 && !cancellation.cancelled())
  {
    RCLCPP_INFO(logger_, "Achieved %f %% of Cartesian path", fraction * 100.);

    // Compute time parameterization to also provide velocities
    // https://groups.google.com/forum/#!topic/moveit-users/MOoFxy2exT4
    robot_trajectory::RobotTrajectory rt(move_group->getRobotModel(), move_group->getName());
    // Use the returned planning snapshot instead of another ROS-time state wait during teardown.
    moveit::core::RobotState reference_state(move_group->getRobotModel());
    reference_state.setToDefaultValues();
    if (!moveit::core::robotStateMsgToRobotState(start_state, reference_state) || cancellation.cancelled())
      return {};
    rt.setRobotTrajectoryMsg(reference_state, trajectory);
    trajectory_processing::TimeOptimalTrajectoryGeneration time_parameterization;
    bool success = time_parameterization.computeTimeStamps(rt, velocity_scaling_factor, acceleration_scaling_factor);
    RCLCPP_INFO(logger_, "Computing time stamps %s", success ? "SUCCEEDED" : "FAILED");

    if (success && !cancellation.cancelled())
    {
      auto plan = std::make_shared<moveit::planning_interface::MoveGroupInterface::Plan>();
      rt.getRobotTrajectoryMsg(plan->trajectory);
      plan->planning_time = (rclcpp::Clock().now() - start).seconds();
      return plan;
    }
  }
  return {};
}

void MotionPlanningFrame::queueFinishedOperation(bool success, bool execute, ExecutionJob::Generation generation,
                                                 const moveit::planning_interface::MoveGroupInterfacePtr& move_group,
                                                 const moveit::planning_interface::MoveGroupInterface::PlanPtr& plan)
{
  QMetaObject::invokeMethod(
      this,
      [this, success, execute, generation, move_group, plan] {
        if (!execution_job_.isCurrent(generation))
          return;
        // Keep controls locked even if the worker finished before this queued callback arrives.
        execution_job_.wait();
        const bool stopped = !planning_activity_.canStop();
        const bool usable_plan = success && !execute && !stopped && plan && move_group == move_group_;
        planning_activity_.finish(usable_plan ? plan : nullptr);
        planned_move_group_ = usable_plan ? move_group : nullptr;
        if (execute)
        {
          onFinishedExecution(success && !stopped);
        }
        else
        {
          ui_->result_label->setText(usable_plan ?
                                         QString("Time: ").append(QString::number(plan->planning_time, 'f', 3)) :
                                         QString(stopped ? "Stopped" : "Failed"));
          Q_EMIT planningFinished();
        }
        updateExecutionControls();
      },
      Qt::QueuedConnection);
}

void MotionPlanningFrame::queueFailedOperation(bool execute, ExecutionJob::Generation generation,
                                               const moveit::planning_interface::MoveGroupInterfacePtr& move_group,
                                               std::exception_ptr exception)
{
  try
  {
    std::rethrow_exception(std::move(exception));
  }
  catch (const std::exception& error)
  {
    RCLCPP_ERROR(logger_, "Planning or execution job failed: %s", error.what());
  }
  catch (...)
  {
    RCLCPP_ERROR(logger_, "Planning or execution job failed with an unknown exception");
  }
  queueFinishedOperation(false, execute, generation, move_group);
}

void MotionPlanningFrame::onFinishedExecution(bool success)
{
  // visualize result of execution
  if (success)
  {
    ui_->result_label->setText("Executed");
  }
  else
  {
    ui_->result_label->setText(!ui_->stop_button->isEnabled() ? "Stopped" : "Failed");
  }
  // update query start state to current if necessary
  if (ui_->start_state_combo_box->currentText() == "<current>")
    startStateTextChanged(ui_->start_state_combo_box->currentText());

  // update query goal state (from previous or to current)
  // also ensures that joints tab shows goal state model
  goalStateTextChanged(ui_->goal_state_combo_box->currentText());
}

void MotionPlanningFrame::onNewPlanningSceneState()
{
  moveit::core::RobotState current(planning_display_->getPlanningSceneRO()->getCurrentState());
  if (ui_->start_state_combo_box->currentText() == "<current>")
  {
    planning_display_->setQueryStartState(current);
    planning_display_->rememberPreviousStartState();
  }
  if (ui_->goal_state_combo_box->currentText() == "<current>")
    planning_display_->setQueryGoalState(current);
}

void MotionPlanningFrame::startStateTextChanged(const QString& start_state)
{
  // use background job: fetching the current state might take up to a second
  planning_display_->addBackgroundJob([this, state = start_state.toStdString()] { startStateTextChangedExec(state); },
                                      "update start state");
}

void MotionPlanningFrame::startStateTextChangedExec(const std::string& start_state)
{
  moveit::core::RobotState start = *planning_display_->getQueryStartState();
  updateQueryStateHelper(start, start_state);
  planning_display_->setQueryStartState(start);
}

void MotionPlanningFrame::goalStateTextChanged(const QString& goal_state)
{
  // use background job: fetching the current state might take up to a second
  planning_display_->addBackgroundJob([this, state = goal_state.toStdString()] { goalStateTextChangedExec(state); },
                                      "update goal state");
}

void MotionPlanningFrame::goalStateTextChangedExec(const std::string& goal_state)
{
  moveit::core::RobotState goal = *planning_display_->getQueryGoalState();
  updateQueryStateHelper(goal, goal_state);
  planning_display_->setQueryGoalState(goal);
}

void MotionPlanningFrame::planningGroupTextChanged(const QString& planning_group)
{
  planning_display_->changePlanningGroup(planning_group.toStdString());
}

void MotionPlanningFrame::updateQueryStateHelper(moveit::core::RobotState& state, const std::string& v)
{
  if (v == "<random>")
  {
    configureWorkspace();
    if (const moveit::core::JointModelGroup* jmg =
            state.getJointModelGroup(planning_display_->getCurrentPlanningGroup()))
      state.setToRandomPositions(jmg);
    return;
  }

  if (v == "<random valid>")
  {
    configureWorkspace();

    if (const moveit::core::JointModelGroup* jmg =
            state.getJointModelGroup(planning_display_->getCurrentPlanningGroup()))
    {
      // Loop until a collision free state is found
      static const int MAX_ATTEMPTS = 100;
      int attempt_count = 0;  // prevent loop for going forever
      while (attempt_count < MAX_ATTEMPTS)
      {
        // Generate random state
        state.setToRandomPositions(jmg);

        state.update();  // prevent dirty transforms

        // Test for collision
        if (planning_display_->getPlanningSceneRO()->isStateValid(state, "", false))
          break;

        attempt_count++;
      }
      // Explain if no valid rand state found
      if (attempt_count >= MAX_ATTEMPTS)
        RCLCPP_WARN(logger_, "Unable to find a random collision free configuration after %d attempts", MAX_ATTEMPTS);
    }
    else
    {
      RCLCPP_WARN_STREAM(logger_, "Unable to get joint model group " << planning_display_->getCurrentPlanningGroup());
    }
    return;
  }

  if (v == "<current>")
  {
    rclcpp::Time t = node_->now();
    planning_display_->waitForCurrentRobotState(t);
    const planning_scene_monitor::LockedPlanningSceneRO& ps = planning_display_->getPlanningSceneRO();
    if (ps)
      state = ps->getCurrentState();
    return;
  }

  if (v == "<same as goal>")
  {
    state = *planning_display_->getQueryGoalState();
    return;
  }

  if (v == "<same as start>")
  {
    state = *planning_display_->getQueryStartState();
    return;
  }

  if (v == "<previous>")
  {
    state = planning_display_->getPreviousState();
    return;
  }

  // maybe it is a named state
  if (const moveit::core::JointModelGroup* jmg = state.getJointModelGroup(planning_display_->getCurrentPlanningGroup()))
    state.setToDefaultValues(jmg, v);
}

void MotionPlanningFrame::populatePlannersList(const std::vector<moveit_msgs::msg::PlannerInterfaceDescription>& desc)
{
  ui_->planning_pipeline_combo_box->clear();

  planner_descriptions_ = desc;
  size_t default_planner_index = 0;
  for (auto& d : planner_descriptions_)
  {
    QString item_text(d.pipeline_id.c_str());
    // Check for default planning pipeline
    if (d.pipeline_id == default_planning_pipeline_)
    {
      if (item_text.isEmpty())
        item_text = QString::fromStdString(d.name);
      default_planner_index = ui_->planning_pipeline_combo_box->count();
    }
    ui_->planning_pipeline_combo_box->addItem(item_text);
  }
  QFont font;
  font.setBold(true);
  ui_->planning_pipeline_combo_box->setItemData(default_planner_index, font, Qt::FontRole);

  // Select default pipeline - triggers populatePlannerDescription() via callback
  if (!planner_descriptions_.empty())
    ui_->planning_pipeline_combo_box->setCurrentIndex(default_planner_index);
}

void MotionPlanningFrame::populatePlannerDescription(const moveit_msgs::msg::PlannerInterfaceDescription& desc)
{
  std::string group = planning_display_->getCurrentPlanningGroup();
  RCLCPP_DEBUG(logger_, "Found %zu planners for group '%s' and pipeline '%s'", desc.planner_ids.size(), group.c_str(),
               desc.pipeline_id.c_str());
  ui_->planning_algorithm_combo_box->clear();

  // set the label for the planning library
  ui_->library_label->setText(QString::fromStdString(desc.name));
  ui_->library_label->setStyleSheet("QLabel { color : green; font: bold }");

  bool found_group = false;
  // the name of a planner is either "GROUP[planner_id]" or "planner_id"
  if (!group.empty())
  {
    for (const std::string& planner_id : desc.planner_ids)
    {
      RCLCPP_DEBUG(logger_, "planner id: %s", planner_id.c_str());
      if (planner_id == group)
      {
        found_group = true;
      }
      else if (planner_id.substr(0, group.length()) == group)
      {
        if (planner_id.size() > group.length() && planner_id[group.length()] == '[')
        {
          std::string id = planner_id.substr(group.length());
          if (id.size() > 2)
          {
            id.resize(id.length() - 1);
            ui_->planning_algorithm_combo_box->addItem(QString::fromStdString(id.substr(1)));
          }
        }
      }
    }
  }
  if (ui_->planning_algorithm_combo_box->count() == 0 && !found_group)
  {
    for (const std::string& planner_id : desc.planner_ids)
      ui_->planning_algorithm_combo_box->addItem(QString::fromStdString(planner_id));
  }

  ui_->planning_algorithm_combo_box->insertItem(0, "<unspecified>");

  // retrieve default planner config from parameter server
  const std::string& default_planner_config = move_group_->getDefaultPlannerId(found_group ? group : std::string());
  int default_index = ui_->planning_algorithm_combo_box->findText(QString::fromStdString(default_planner_config));
  if (default_index < 0)
    default_index = 0;  // 0 is <unspecified> fallback
  ui_->planning_algorithm_combo_box->setCurrentIndex(default_index);

  QFont font;
  font.setBold(true);
  ui_->planning_algorithm_combo_box->setItemData(default_index, font, Qt::FontRole);
}

void MotionPlanningFrame::populateConstraintsList()
{
  if (move_group_)
    planning_display_->addMainLoopJob([this]() { populateConstraintsList(move_group_->getKnownConstraints()); });
}

void MotionPlanningFrame::populateConstraintsList(const std::vector<std::string>& constr)
{
  ui_->path_constraints_combo_box->clear();
  ui_->path_constraints_combo_box->addItem("None");
  for (const std::string& constraint : constr)
    ui_->path_constraints_combo_box->addItem(QString::fromStdString(constraint));
}

void MotionPlanningFrame::constructPlanningRequest(moveit_msgs::msg::MotionPlanRequest& mreq)
{
  mreq.group_name = planning_display_->getCurrentPlanningGroup();
  mreq.num_planning_attempts = ui_->planning_attempts->value();
  mreq.allowed_planning_time = ui_->planning_time->value();
  mreq.max_velocity_scaling_factor = ui_->velocity_scaling_factor->value();
  mreq.max_acceleration_scaling_factor = ui_->acceleration_scaling_factor->value();
  moveit::core::robotStateToRobotStateMsg(*planning_display_->getQueryStartState(), mreq.start_state);
  mreq.workspace_parameters.min_corner.x = ui_->wcenter_x->value() - ui_->wsize_x->value() / 2.0;
  mreq.workspace_parameters.min_corner.y = ui_->wcenter_y->value() - ui_->wsize_y->value() / 2.0;
  mreq.workspace_parameters.min_corner.z = ui_->wcenter_z->value() - ui_->wsize_z->value() / 2.0;
  mreq.workspace_parameters.max_corner.x = ui_->wcenter_x->value() + ui_->wsize_x->value() / 2.0;
  mreq.workspace_parameters.max_corner.y = ui_->wcenter_y->value() + ui_->wsize_y->value() / 2.0;
  mreq.workspace_parameters.max_corner.z = ui_->wcenter_z->value() + ui_->wsize_z->value() / 2.0;
  moveit::core::RobotStateConstPtr s = planning_display_->getQueryGoalState();
  const moveit::core::JointModelGroup* jmg = s->getJointModelGroup(mreq.group_name);
  if (jmg)
  {
    mreq.goal_constraints.resize(1);
    mreq.goal_constraints[0] = kinematic_constraints::constructGoalConstraints(*s, jmg);
  }
}

void MotionPlanningFrame::configureWorkspace()
{
  moveit::core::VariableBounds bx, by, bz;
  bx.position_bounded_ = by.position_bounded_ = bz.position_bounded_ = true;

  moveit::core::JointModel::Bounds b(3);
  bx.min_position_ = ui_->wcenter_x->value() - ui_->wsize_x->value() / 2.0;
  bx.max_position_ = ui_->wcenter_x->value() + ui_->wsize_x->value() / 2.0;
  by.min_position_ = ui_->wcenter_y->value() - ui_->wsize_y->value() / 2.0;
  by.max_position_ = ui_->wcenter_y->value() + ui_->wsize_y->value() / 2.0;
  bz.min_position_ = ui_->wcenter_z->value() - ui_->wsize_z->value() / 2.0;
  bz.max_position_ = ui_->wcenter_z->value() + ui_->wsize_z->value() / 2.0;

  if (move_group_)
  {
    move_group_->setWorkspace(bx.min_position_, by.min_position_, bz.min_position_, bx.max_position_, by.max_position_,
                              bz.max_position_);
  }
  planning_scene_monitor::PlanningSceneMonitorPtr psm = planning_display_->getPlanningSceneMonitor();
  // get non-const access to the robot_model and update planar & floating joints as indicated by the workspace settings
  if (psm && psm->getRobotModelLoader() && psm->getRobotModelLoader()->getModel())
  {
    const moveit::core::RobotModelPtr& robot_model = psm->getRobotModelLoader()->getModel();
    const std::vector<moveit::core::JointModel*>& jm = robot_model->getJointModels();
    for (moveit::core::JointModel* joint : jm)
    {
      if (joint->getType() == moveit::core::JointModel::PLANAR)
      {
        joint->setVariableBounds(joint->getName() + "/" + joint->getLocalVariableNames()[0], bx);
        joint->setVariableBounds(joint->getName() + "/" + joint->getLocalVariableNames()[1], by);
      }
      else if (joint->getType() == moveit::core::JointModel::FLOATING)
      {
        joint->setVariableBounds(joint->getName() + "/" + joint->getLocalVariableNames()[0], bx);
        joint->setVariableBounds(joint->getName() + "/" + joint->getLocalVariableNames()[1], by);
        joint->setVariableBounds(joint->getName() + "/" + joint->getLocalVariableNames()[2], bz);
      }
    }
  }
}

void MotionPlanningFrame::configureForPlanning()
{
  move_group_->setStartState(*planning_display_->getQueryStartState());
  move_group_->setJointValueTarget(*planning_display_->getQueryGoalState());
  move_group_->setPlanningTime(ui_->planning_time->value());
  move_group_->setNumPlanningAttempts(ui_->planning_attempts->value());
  move_group_->setMaxVelocityScalingFactor(ui_->velocity_scaling_factor->value());
  move_group_->setMaxAccelerationScalingFactor(ui_->acceleration_scaling_factor->value());
  configureWorkspace();
  if (static_cast<bool>(planning_display_))
    planning_display_->dropVisualizedTrajectory();
}

void MotionPlanningFrame::remotePlanCallback(const std_msgs::msg::Empty::ConstSharedPtr& /*msg*/)
{
  QMetaObject::invokeMethod(
      this, [this] { planButtonClicked(); }, Qt::QueuedConnection);
}

void MotionPlanningFrame::remoteExecuteCallback(const std_msgs::msg::Empty::ConstSharedPtr& /*msg*/)
{
  QMetaObject::invokeMethod(
      this, [this] { executeButtonClicked(); }, Qt::QueuedConnection);
}

void MotionPlanningFrame::remoteStopCallback(const std_msgs::msg::Empty::ConstSharedPtr& /*msg*/)
{
  QMetaObject::invokeMethod(
      this, [this] { stopButtonClicked(); }, Qt::QueuedConnection);
}

void MotionPlanningFrame::remoteUpdateStartStateCallback(const std_msgs::msg::Empty::ConstSharedPtr& /*msg*/)
{
  if (move_group_ && planning_display_)
  {
    planning_display_->waitForCurrentRobotState(node_->get_clock()->now());
    const planning_scene_monitor::LockedPlanningSceneRO& ps = planning_display_->getPlanningSceneRO();
    if (ps)
    {
      moveit::core::RobotState state = ps->getCurrentState();
      planning_display_->setQueryStartState(state);
    }
  }
}

void MotionPlanningFrame::remoteUpdateGoalStateCallback(const std_msgs::msg::Empty::ConstSharedPtr& /*msg*/)
{
  if (move_group_ && planning_display_)
  {
    planning_display_->waitForCurrentRobotState(node_->get_clock()->now());
    const planning_scene_monitor::LockedPlanningSceneRO& ps = planning_display_->getPlanningSceneRO();
    if (ps)
    {
      moveit::core::RobotState state = ps->getCurrentState();
      planning_display_->setQueryGoalState(state);
    }
  }
}

void MotionPlanningFrame::remoteUpdateCustomStartStateCallback(const moveit_msgs::msg::RobotState::ConstSharedPtr& msg)
{
  moveit_msgs::msg::RobotState msg_no_attached(*msg);
  msg_no_attached.attached_collision_objects.clear();
  msg_no_attached.is_diff = true;
  if (move_group_ && planning_display_)
  {
    planning_display_->waitForCurrentRobotState(node_->get_clock()->now());
    const planning_scene_monitor::LockedPlanningSceneRO& ps = planning_display_->getPlanningSceneRO();
    if (ps)
    {
      auto state = std::make_shared<moveit::core::RobotState>(ps->getCurrentState());
      moveit::core::robotStateMsgToRobotState(ps->getTransforms(), msg_no_attached, *state);
      planning_display_->setQueryStartState(*state);
    }
  }
}

void MotionPlanningFrame::remoteUpdateCustomGoalStateCallback(const moveit_msgs::msg::RobotState::ConstSharedPtr& msg)
{
  moveit_msgs::msg::RobotState msg_no_attached(*msg);
  msg_no_attached.attached_collision_objects.clear();
  msg_no_attached.is_diff = true;
  if (move_group_ && planning_display_)
  {
    planning_display_->waitForCurrentRobotState(node_->get_clock()->now());
    const planning_scene_monitor::LockedPlanningSceneRO& ps = planning_display_->getPlanningSceneRO();
    if (ps)
    {
      auto state = std::make_shared<moveit::core::RobotState>(ps->getCurrentState());
      moveit::core::robotStateMsgToRobotState(ps->getTransforms(), msg_no_attached, *state);
      planning_display_->setQueryGoalState(*state);
    }
  }
}
}  // namespace moveit_rviz_plugin
