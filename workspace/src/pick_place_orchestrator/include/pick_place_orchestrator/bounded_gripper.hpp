#pragma once

#include "pick_place_orchestrator/bounded_action.hpp"

namespace pick_place_orchestrator
{
using GripperAction = moveit_msgs::action::MoveGroup;
using GripperClient = rclcpp_action::Client<GripperAction>;
using GripperGoal = rclcpp_action::ClientGoalHandle<GripperAction>;
using GripperClock = ExecutionClock;

inline moveit::core::MoveItErrorCode runBoundedGripper(
    const rclcpp::Node::SharedPtr & node, const GripperClient::SharedPtr & client,
    const GripperAction::Goal & goal, const std::atomic_bool & halt, std::atomic_bool & unresolved,
    const GripperClock::duration budget=std::chrono::seconds(45))
{
  if (goal.planning_options.plan_only) {
    return moveit::core::MoveItErrorCode::FAILURE;
  }
  return runBoundedAction(node, client, goal, halt, unresolved, "R5_GRIPPER_ACTION", budget);
}
}
