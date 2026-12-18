#pragma once

#include <cstdlib>
#include <string_view>
#include <thread>
#include <moveit_msgs/action/execute_trajectory.hpp>
#include <moveit_msgs/action/move_group.hpp>
#include <base_placement_optimizer/action/optimize_placement.hpp>
#include <base_placement_optimizer/srv/get_placement_receipt.hpp>
#include <rclcpp/executors/single_threaded_executor.hpp>
#include "pick_place_orchestrator/bounded_action.hpp"

namespace pick_place_orchestrator
{
class ArmExecutionChannel
{
public:
  using Action = moveit_msgs::action::ExecuteTrajectory;
  using GripperClient = rclcpp_action::Client<moveit_msgs::action::MoveGroup>;
  using OptimizeAction = base_placement_optimizer::action::OptimizePlacement;
  using OptimizeClient = rclcpp_action::Client<OptimizeAction>;
  using Receipt = base_placement_optimizer::srv::GetPlacementReceipt;
  using ReceiptClient = rclcpp::Client<Receipt>;

  explicit ArmExecutionChannel(const rclcpp::Node::SharedPtr & node, bool isolate_optimizer=false,
                              bool isolate_gripper=false, bool isolate_plan=false)
  : node_(node),
    group_(node->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive, false)),
    client_(rclcpp_action::create_client<Action>(node, "execute_trajectory", group_))
  {
    if (isolate_optimizer) {
      optimizer_=rclcpp_action::create_client<OptimizeAction>(node, "optimize_placement", group_);
      const char *receipt_option=std::getenv("MIE1075_R5_OPTIMIZER_RECEIPT");
      if (receipt_option && std::string_view(receipt_option)=="1") {
        receipt_=node->create_client<Receipt>("optimize_placement_receipt",rmw_qos_profile_services_default,group_);
      }
    }
    if (isolate_gripper || isolate_plan) {
      gripper_=rclcpp_action::create_client<moveit_msgs::action::MoveGroup>(node, "move_action", group_);
    }
    executor_.add_callback_group(group_, node_->get_node_base_interface());
    thread_ = std::thread([this] {
      while (rclcpp::ok(node_->get_node_base_interface()->get_context()) && !stop_.load()) {
        executor_.spin_once(std::chrono::milliseconds(20));
      }
    });
  }

  ~ArmExecutionChannel()
  {
    stop_.store(true);
    if (thread_.joinable()) {
      thread_.join();
    }
  }

  OptimizeClient::SharedPtr optimizer() const { return optimizer_; }
  ReceiptClient::SharedPtr receipt() const { return receipt_; }
  GripperClient::SharedPtr gripper() const { return gripper_; }

  moveit::core::MoveItErrorCode planOnly(const moveit_msgs::msg::MotionPlanRequest & request,
      const std::atomic_bool & halt,
      moveit::planning_interface::MoveGroupInterface::Plan & plan,
      const ExecutionClock::duration budget=std::chrono::seconds(30))
  {
    using MoveGroup = moveit_msgs::action::MoveGroup;
    using Error = moveit::core::MoveItErrorCode;
    plan = moveit::planning_interface::MoveGroupInterface::Plan{};
    if (!gripper_ || halt.load() || plan_unresolved_.load() ||
        !gripper_->wait_for_action_server(std::chrono::seconds(2))) {
      RCLCPP_ERROR(node_->get_logger(), "R5_PICKUP_PLAN_ACTION not sent: unresolved or unavailable");
      return Error::FAILURE;
    }
    MoveGroup::Goal goal;
    goal.request=request;
    goal.planning_options.plan_only=true;
    goal.planning_options.look_around=false;
    goal.planning_options.replan=false;
    goal.planning_options.planning_scene_diff.is_diff=true;
    goal.planning_options.planning_scene_diff.robot_state.is_diff=true;
    MoveGroup::Result::SharedPtr response;
    const auto code=runBoundedAction(node_,gripper_,goal,halt,plan_unresolved_,
                                    "R5_PICKUP_PLAN_ACTION",budget,&response);
    if(code!=Error::SUCCESS){
      if(response && response->error_code.val!=Error::SUCCESS)
        return Error(response->error_code);
      return code;
    }
    plan.trajectory=response->planned_trajectory;
    plan.start_state=response->trajectory_start;
    plan.planning_time=response->planning_time;
    return code;
  }

  moveit::core::MoveItErrorCode execute(
      const moveit_msgs::msg::RobotTrajectory & trajectory, const std::atomic_bool & halt)
  {
    Action::Goal goal;
    goal.trajectory = trajectory;
    if (halt.load() || unresolved_.load() ||
        !client_->wait_for_action_server(std::chrono::seconds(2))) {
      RCLCPP_ERROR(node_->get_logger(), "R5_ARM_EXEC_ACTION not sent: halted, unresolved, or unavailable");
      return moveit::core::MoveItErrorCode::FAILURE;
    }
    return runBoundedAction(node_, client_, goal, halt, unresolved_,
                           "R5_ARM_EXEC_ACTION", std::chrono::seconds(40));
  }

private:
  rclcpp::Node::SharedPtr node_;
  rclcpp::CallbackGroup::SharedPtr group_;
  rclcpp_action::Client<Action>::SharedPtr client_;
  OptimizeClient::SharedPtr optimizer_;
  ReceiptClient::SharedPtr receipt_;
  GripperClient::SharedPtr gripper_;
  rclcpp::executors::SingleThreadedExecutor executor_;
  std::atomic_bool stop_{false};
  std::atomic_bool unresolved_{false};
  std::atomic_bool plan_unresolved_{false};
  std::thread thread_;
};
}
