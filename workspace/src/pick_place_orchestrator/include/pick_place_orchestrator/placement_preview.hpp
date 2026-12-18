#pragma once

#include <chrono>
#include <string>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <moveit/move_group_interface/move_group_interface.hpp>
#include <moveit_msgs/msg/planning_scene.hpp>
#include <rclcpp/rclcpp.hpp>

namespace pick_place_orchestrator
{
// Does not update the MoveGroup scene or execute a trajectory.
bool checkFuturePlacement(
  const rclcpp::Node::SharedPtr & node,
  const std::shared_ptr<moveit::planning_interface::MoveGroupInterface> & group,
  const moveit_msgs::msg::PlanningScene & scene,
  const geometry_msgs::msg::PoseStamped & model_frame_goal,
  const std::string & transfer_planner,
  double contact_width_m,
  std::chrono::steady_clock::time_point deadline, bool &search_exhausted);
}
