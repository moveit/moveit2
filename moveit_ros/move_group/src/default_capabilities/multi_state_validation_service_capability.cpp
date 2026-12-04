#include "multi_state_validation_service_capability.hpp"
#include <moveit/collision_detection/collision_tools.hpp>
#include <moveit/move_group/capability_names.hpp>
#include <moveit/moveit_cpp/moveit_cpp.hpp>
#include <moveit/robot_state/conversions.hpp>
#include <moveit/utils/logger.hpp>
#include <moveit/utils/message_checks.hpp>

namespace move_group
{

void MoveGroupMultiStateValidationService::initialize()
{
  validity_service_ = context_->moveit_cpp_->getNode()->create_service<moveit_msgs::srv::GetMultiStateValidity>(
      MULTI_STATE_VALIDITY_SERVICE_NAME,
      [this](const std::shared_ptr<rmw_request_id_t>& request_header,
             const std::shared_ptr<moveit_msgs::srv::GetMultiStateValidity::Request>& req,
             const std::shared_ptr<moveit_msgs::srv::GetMultiStateValidity::Response>& res) {
        return computeService(request_header, req, res);
      });
}

bool MoveGroupMultiStateValidationService::computeService(
    const std::shared_ptr<rmw_request_id_t>& /* unused */,
    const std::shared_ptr<moveit_msgs::srv::GetMultiStateValidity::Request>& req,
    const std::shared_ptr<moveit_msgs::srv::GetMultiStateValidity::Response>& res)
{
  planning_scene_monitor::LockedPlanningSceneRO ls(context_->planning_scene_monitor_);
  moveit::core::RobotState rs = ls->getCurrentState();
  moveit::core::robotStateMsgToRobotState(req->robot_state, rs);
  for (size_t i = 0; i < req->joint_states.size(); ++i)
  {
    // Reject malformed joint states; RobotState::setVariableValues throws on mismatched array sizes
    const sensor_msgs::msg::JointState& joint_state = req->joint_states[i];
    if ((!joint_state.position.empty() && joint_state.position.size() != joint_state.name.size()) ||
        (!joint_state.velocity.empty() && joint_state.velocity.size() != joint_state.name.size()))
    {
      RCLCPP_ERROR(moveit::getLogger("moveit.ros.move_group.multi_state_validation_service"),
                   "joint_states[%zu] does not have one value per joint name", i);
      res->valid = false;
      break;
    }

    // Update robot state with next set of joint states
    rs.setVariableValues(joint_state);

    // Check validity of given joint state
    res->valid = isStateValid(ls, rs, req->group_name, req->constraints, res->contacts, res->cost_sources,
                              res->constraint_result);

    // This service only checks up to the first invalid joint state,
    // with the result then holding the information about the first invalid
    // state
    if (!res->valid)
    {
      break;
    }
  }
  return true;
}
}  // namespace move_group

#include <pluginlib/class_list_macros.hpp>

PLUGINLIB_EXPORT_CLASS(move_group::MoveGroupMultiStateValidationService, move_group::MoveGroupCapability)
