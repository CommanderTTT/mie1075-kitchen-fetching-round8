#ifndef PICK_PLACE_ORCHESTRATOR__BEHAVIOR_TREE_NODES_HPP_
#define PICK_PLACE_ORCHESTRATOR__BEHAVIOR_TREE_NODES_HPP_

#include "pick_place_orchestrator/mission_transforms.hpp"
#include "pick_place_orchestrator/contact_source_window.hpp"

#include <chrono>
#include <atomic>
#include <optional>
#include <filesystem>
#include <string>
#include <memory>
#include <future>
#include <vector>
#include <mutex>
#include "ros_gz_interfaces/msg/contacts.hpp"

#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "behaviortree_cpp/action_node.h"
#include "behaviortree_cpp/condition_node.h"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "moveit/planning_scene_interface/planning_scene_interface.h"
#include "moveit/move_group_interface/move_group_interface.h"
#include "base_placement_optimizer/action/optimize_placement.hpp"
#include "base_placement_optimizer/srv/get_placement_receipt.hpp"
#include "nav2_msgs/action/navigate_to_pose.hpp"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"

namespace pick_place_orchestrator
{

// Helper to set phase and step on blackboard for feedback
inline void updateBlackboardFeedback(
  const BT::Blackboard::Ptr & blackboard,
  const std::string & phase, const std::string & step, int step_idx)
{
  if (blackboard) {
    blackboard->set("current_phase", phase);
    blackboard->set("current_step", step);
    blackboard->set("step_index", step_idx);
  }
}

// Helper to log and set failure reason on blackboard
inline void reportFailure(
  const BT::Blackboard::Ptr & blackboard, const std::string & reason,
  int step_idx)
{
  if (blackboard) {
    blackboard->set("failure_reason", reason);
    blackboard->set("failed_step_index", step_idx);
  }
  RCLCPP_ERROR(rclcpp::get_logger("BT_Node"), "Step %d Failed: %s", step_idx, reason.c_str());
}

// 0. TargetAcquisition BT Node
class TargetAcquisition : public BT::SyncActionNode
{
public:
  TargetAcquisition(const std::string & name, const BT::NodeConfig & config);
  static BT::PortsList providedPorts();
  BT::NodeStatus tick() override;

private:
  rclcpp::Node::SharedPtr node_;
};

// 1. OptimizePoseAction BT Node
class OptimizePoseAction : public BT::StatefulActionNode
{
public:
  OptimizePoseAction(const std::string & name, const BT::NodeConfig & config);
  static BT::PortsList providedPorts();

  BT::NodeStatus onStart() override;
  BT::NodeStatus onRunning() override;
  void onHalted() override;

private:
  using OptimizePlacement = base_placement_optimizer::action::OptimizePlacement;
  using GoalHandleOptimize = rclcpp_action::ClientGoalHandle<OptimizePlacement>;
  using Receipt=base_placement_optimizer::srv::GetPlacementReceipt;
  using ReceiptClient=rclcpp::Client<Receipt>;
  ReceiptClient::SharedPtr receipt_client_;
  std::optional<ReceiptClient::FutureAndRequestId> receipt_pending_;
  std::chrono::steady_clock::time_point receipt_poll_;
  std::chrono::steady_clock::time_point receipt_inflight_until_;
  int receipt_reads_{0};
  std::filesystem::path local_receipt_path_;
  std::chrono::steady_clock::time_point local_receipt_poll_;

  rclcpp::Node::SharedPtr node_;
  rclcpp_action::Client<OptimizePlacement>::SharedPtr client_;
  std::shared_ptr<const OptimizePlacement::Goal> goal_;
  struct PendingOptimization {
    std::mutex mutex;
    GoalHandleOptimize::SharedPtr handle;
    std::shared_ptr<OptimizePlacement::Result> result;
    bool finished{false};
    bool action_succeeded{false};
    bool cancelled{false};
  };
  std::shared_ptr<PendingOptimization> pending_;
  std::chrono::steady_clock::time_point optimization_started_;
  int step_idx_{0};
};

// 2. NavigateToPoseAction BT Node
class NavigateToPoseAction : public BT::StatefulActionNode
{
public:
  NavigateToPoseAction(const std::string & name, const BT::NodeConfig & config);
  static BT::PortsList providedPorts();

  BT::NodeStatus onStart() override;
  BT::NodeStatus onRunning() override;
  void onHalted() override;

private:
  using NavigateToPose = nav2_msgs::action::NavigateToPose;
  using GoalHandleNav = rclcpp_action::ClientGoalHandle<NavigateToPose>;

  void sendGoal(const geometry_msgs::msg::PoseStamped & pose);

  rclcpp::Node::SharedPtr node_;
  rclcpp_action::Client<NavigateToPose>::SharedPtr client_;
  std::shared_ptr<GoalHandleNav> goal_handle_;
  std::shared_ptr<NavigateToPose::Result> result_;
  bool goal_sent_{false};
  bool result_received_{false};
  bool require_hold_{false};
  rclcpp::Time last_bilateral_contact_{0,0,RCL_ROS_TIME};
  ContactSourceWindow bilateral_contact_window_;
  bool use_contact_source_window_{false};
  bool reported_contact_reordering_{false};
  std::mutex contact_mutex_;
  rclcpp::Subscription<ros_gz_interfaces::msg::Contacts>::SharedPtr contact_sub_;
  bool approach_pending_{false};
  geometry_msgs::msg::PoseStamped parking_pose_;
  int step_idx_{0};
};

// 3. MoveArmAction BT Node (asynchronous MoveGroup wrapper)
class MoveArmAction : public BT::StatefulActionNode
{
public:
  MoveArmAction(const std::string & name, const BT::NodeConfig & config);
  static BT::PortsList providedPorts();

  BT::NodeStatus onStart() override;
  BT::NodeStatus onRunning() override;
  void onHalted() override;

private:
  rclcpp::Node::SharedPtr node_;
  std::shared_ptr<moveit::planning_interface::MoveGroupInterface> move_group_;
  std::shared_ptr<MissionTransforms> transforms_;
  std::shared_ptr<std::atomic_bool> bounded_arm_halt_;
  std::future<moveit::core::MoveItErrorCode> future_;
  bool started_{false};
  int step_idx_{0};
};

// 8. VisualServoAction BT Node
struct VisualServoPrivate;  // defined in visual_servo_action.cpp

class VisualServoAction : public BT::StatefulActionNode
{
public:
  VisualServoAction(const std::string & name, const BT::NodeConfig & config);
  static BT::PortsList providedPorts();

  BT::NodeStatus onStart() override;
  BT::NodeStatus onRunning() override;
  void onHalted() override;

private:
  rclcpp::Node::SharedPtr node_;
  std::shared_ptr<moveit::planning_interface::MoveGroupInterface> move_group_;
  std::future<moveit::core::MoveItErrorCode> future_;
  bool started_{false};
  int step_idx_{0};
  // Fix 5: instance member (NOT static) — one private state per BT node instance
  std::shared_ptr<VisualServoPrivate> d_;
};

// 4. AttachPayloadAction BT Node
class AttachPayloadAction : public BT::SyncActionNode
{
public:
  AttachPayloadAction(const std::string & name, const BT::NodeConfig & config);
  static BT::PortsList providedPorts();

  BT::NodeStatus tick() override;

private:
  rclcpp::Node::SharedPtr node_;
};

// 5. DetachPayloadAction BT Node
class DetachPayloadAction : public BT::SyncActionNode
{
public:
  DetachPayloadAction(const std::string & name, const BT::NodeConfig & config);
  static BT::PortsList providedPorts();

  BT::NodeStatus tick() override;

private:
  rclcpp::Node::SharedPtr node_;
};

// 6. GripperControlAction BT Node
class GripperControlAction : public BT::StatefulActionNode
{
public:
  GripperControlAction(const std::string & name, const BT::NodeConfig & config);
  static BT::PortsList providedPorts();

  BT::NodeStatus onStart() override;
  BT::NodeStatus onRunning() override;
  void onHalted() override;

private:
  rclcpp::Node::SharedPtr node_;
  std::shared_ptr<moveit::planning_interface::MoveGroupInterface> gripper_group_;
  std::future<moveit::core::MoveItErrorCode> future_;
  std::shared_ptr<std::atomic_bool> bounded_halt_;
  bool started_{false};
  int step_idx_{0};
};

// 7. CheckPoseCondition BT Node
class CheckPoseCondition : public BT::ConditionNode
{
public:
  CheckPoseCondition(const std::string & name, const BT::NodeConfig & config);
  static BT::PortsList providedPorts();

  BT::NodeStatus tick() override;
};

}  // namespace pick_place_orchestrator

#endif  // PICK_PLACE_ORCHESTRATOR__BEHAVIOR_TREE_NODES_HPP_
