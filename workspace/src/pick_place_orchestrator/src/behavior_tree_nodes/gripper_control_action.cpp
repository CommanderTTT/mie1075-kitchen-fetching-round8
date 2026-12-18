#include <algorithm>
#include <map>
#include "pick_place_orchestrator/behavior_tree_nodes.hpp"
#include <cmath>
#include <cstdlib>
#include <string_view>
#include "pick_place_orchestrator/bounded_gripper.hpp"

namespace pick_place_orchestrator
{
namespace
{
// A missing terminal result is a graph-level interlock, not a retry signal.
std::atomic_bool unresolved_gripper_result{false};
}


GripperControlAction::GripperControlAction(const std::string & name, const BT::NodeConfig & config)
: BT::StatefulActionNode(name, config)
{
  node_ = config.blackboard->get<rclcpp::Node::SharedPtr>("node");
  if (!node_) {
    throw std::runtime_error("GripperControlAction: Could not find 'node' on blackboard");
  }
  gripper_group_ = std::make_shared<moveit::planning_interface::MoveGroupInterface>(node_, "hand");
}

BT::PortsList GripperControlAction::providedPorts()
{
  return {
    BT::InputPort<std::string>("command"),
    BT::InputPort<bool>("preserve_center",false,"Open by equal finger increments without shifting the held centre"),
    BT::InputPort<double>("closing_position",-1.,"Optional Stage3 symmetric closing target; negative preserves legacy named closed"),
    BT::InputPort<double>("opening_position",-1.,"Optional checked Stage3 opening; negative keeps named legacy target"),
    BT::InputPort<std::vector<double>>("checked_opening"),
    BT::InputPort<std::string>("phase"),
    BT::InputPort<std::string>("step"),
    BT::InputPort<int>("step_index")
  };
}

BT::NodeStatus GripperControlAction::onStart()
{
  started_ = false;

  std::string phase = "UNKNOWN_PHASE";
  std::string step = "UNKNOWN_STEP";
  step_idx_ = 0;
  getInput("phase", phase);
  getInput("step", step);
  getInput("step_index", step_idx_);

  updateBlackboardFeedback(config().blackboard, phase, step, step_idx_);

  std::string command;
  if (!getInput("command", command) || command.empty()) {
    reportFailure(config().blackboard, "Missing input port 'command'", step_idx_);
    return BT::NodeStatus::FAILURE;
  }

  // Normalize command to the MoveIt SRDF names
  std::string target_state = command;
  if (command == "close" || command == "closed") {
    target_state = "closed";
  } else if (command == "open") {
    target_state = "open";
  } else if (command == "pre_grasp") {
    target_state = "pre_grasp";
  }

  RCLCPP_INFO(node_->get_logger(), "GripperControlAction: Setting gripper target state to '%s'",
      target_state.c_str());

  if (!gripper_group_->setNamedTarget(target_state)) {
    reportFailure(config().blackboard,
        "Failed to set gripper target state to: '" + target_state + "'", step_idx_);
    return BT::NodeStatus::FAILURE;
  }

  double opening=-1.;getInput("opening_position",opening);
  if(opening>=0.) {
    if(command!="open"||!std::isfinite(opening)||opening>.06||!gripper_group_->setJointValueTarget(std::vector<double>{opening,opening})) {reportFailure(config().blackboard,"Invalid Stage3 gripper opening",step_idx_);return BT::NodeStatus::FAILURE;}
  }
  if(getInput<bool>("preserve_center").value()) {
    auto current=gripper_group_->getCurrentJointValues();
    if(command!="open"||current.size()!=2){reportFailure(config().blackboard,"Invalid centre-preserving release",step_idx_);return BT::NodeStatus::FAILURE;}
    const double increment=std::min(.06-current[0],.06-current[1]);
    if(!std::isfinite(increment)||increment<=0||.01+current[0]+current[1]+2*increment<.075||!gripper_group_->setJointValueTarget(std::vector<double>{current[0]+increment,current[1]+increment})){reportFailure(config().blackboard,"Insufficient release aperture",step_idx_);return BT::NodeStatus::FAILURE;}
  }
  std::vector<double> checked;
  if(getInput("checked_opening",checked).has_value() && !checked.empty()){
    const auto state=gripper_group_->getCurrentState(.5);
    if(!state || command!="open" || !getInput<bool>("preserve_center").value() ||
       checked.size()!=4 || !std::all_of(checked.begin(),checked.end(),[](double v){return std::isfinite(v);}) ||
       std::abs(state->getVariablePosition("finger_left_joint")-checked[0])>.001 ||
       std::abs(state->getVariablePosition("finger_right_joint")-checked[1])>.001 ||
       checked[2] <= checked[0] || checked[3] <= checked[1] ||
       checked[2]>.06 || checked[3]>.06 || .01+checked[2]+checked[3]<.075 ||
       std::abs((checked[2]-checked[0])-(checked[3]-checked[1]))>1e-6 ||
       !gripper_group_->setJointValueTarget(std::map<std::string,double>{
         {"finger_left_joint",checked[2]},{"finger_right_joint",checked[3]}})){
      reportFailure(config().blackboard,"Measured gripper state differs from certified opening",step_idx_);
      return BT::NodeStatus::FAILURE;
    }
  }
  double closing=-1.;getInput("closing_position",closing);
  if(closing>=0.) {
    if((command!="close"&&command!="closed")||!std::isfinite(closing)||closing>.03||!gripper_group_->setJointValueTarget(std::vector<double>{closing,closing})){reportFailure(config().blackboard,"Invalid Stage3 gripper closing target",step_idx_);return BT::NodeStatus::FAILURE;}
  }
  const char *option = std::getenv("MIE1075_R5_BOUNDED_GRIPPER");
  bounded_halt_.reset();
  if (option && std::string_view(option) == "1") {
    bounded_halt_ = std::make_shared<std::atomic_bool>(false);
    const auto group = gripper_group_;
    const auto node = node_;
    const auto halt = bounded_halt_;
    GripperAction::Goal goal;
    group->constructMotionPlanRequest(goal.request);
    goal.planning_options.plan_only = false;
    goal.planning_options.look_around = false;
    goal.planning_options.replan = false;
    goal.planning_options.replan_delay = 2.0;
    goal.planning_options.planning_scene_diff.is_diff = true;
    goal.planning_options.planning_scene_diff.robot_state.is_diff = true;
    GripperClient::SharedPtr client;
    (void)config().blackboard->get("gripper_callback_client",client);
    if(client){
      RCLCPP_INFO(node_->get_logger(),"R5_GRIPPER_CHANNEL owned MoveGroup client");
    }else{
      client=GripperClient::SharedPtr(group,&group->getMoveGroupClient());
    }
    future_ = std::async(std::launch::async, [node, client, halt, goal]() {
      return runBoundedGripper(node, client, goal, *halt, unresolved_gripper_result);
    });
  } else {
    const auto group = gripper_group_;
    future_ = std::async(std::launch::async, [group]() { return group->move(); });
  }
  started_ = true;

  return BT::NodeStatus::RUNNING;
}

BT::NodeStatus GripperControlAction::onRunning()
{
  if (started_) {
    if (future_.wait_for(std::chrono::seconds(0)) == std::future_status::ready) {
      moveit::core::MoveItErrorCode result = future_.get();
      if (result == moveit::core::MoveItErrorCode::SUCCESS) {
        RCLCPP_INFO(node_->get_logger(),
            "GripperControlAction: Gripper motion completed successfully.");
        return BT::NodeStatus::SUCCESS;
      } else {
        reportFailure(config().blackboard,
            "Gripper motion failed with error code: " + std::to_string(result.val), step_idx_);
        return BT::NodeStatus::FAILURE;
      }
    }
  }
  return BT::NodeStatus::RUNNING;
}

void GripperControlAction::onHalted()
{
  if (bounded_halt_) {
    bounded_halt_->store(true);
    return;
  }
  if (gripper_group_) {
    RCLCPP_INFO(node_->get_logger(), "GripperControlAction: Halted. Stopping gripper movement.");
    gripper_group_->stop();
  }
}

}  // namespace pick_place_orchestrator
