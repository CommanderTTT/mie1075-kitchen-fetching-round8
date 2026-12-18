#include "pick_place_orchestrator/tree_callback_lifetime.hpp"
#include "pick_place_orchestrator/evidence_paths.hpp"
#include "pick_place_orchestrator/kitchen_payload.hpp"
#include "pick_place_orchestrator/behavior_tree_nodes.hpp"
#include <cmath>
#include <cstdlib>
#include <string_view>
#include <nlohmann/json.hpp>
#include <fstream>
#include <filesystem>
#include <std_srvs/srv/trigger.hpp>

namespace pick_place_orchestrator
{
namespace {void navEvidence(const rclcpp::Node::SharedPtr &node,nlohmann::json j){
 const char *folder=std::getenv("GRASP_EVIDENCE");if(!folder)return;
 try{std::filesystem::path root=std::filesystem::weakly_canonical(folder);if(!isWorkspaceEvidencePath(root))return;static std::mutex mutex;std::lock_guard<std::mutex> lock(mutex);j["clock_sim"]=node->now().seconds();std::ofstream file(root/"navigation_events.jsonl",std::ios::app);file<<j.dump()<<"\n";file.flush();}catch(const std::exception &e){RCLCPP_WARN(node->get_logger(),"Navigation evidence write failed: %s",e.what());}
}}


NavigateToPoseAction::NavigateToPoseAction(const std::string & name, const BT::NodeConfig & config)
: BT::StatefulActionNode(name, config)
{
  node_ = config.blackboard->get<rclcpp::Node::SharedPtr>("node");
  if (!node_) {
    throw std::runtime_error("NavigateToPoseAction: Could not find 'node' on blackboard");
  }
  client_ = rclcpp_action::create_client<NavigateToPose>(node_, "navigate_to_pose");
  const char * source_window=std::getenv("MIE1075_R5_CONTACT_SOURCE_WINDOW");
  use_contact_source_window_=source_window && std::string_view(source_window)=="1";
  if(node_->get_parameter_or<bool>("stage3_capture_trajectories",false)) {
    contact_sub_=node_->create_subscription<ros_gz_interfaces::msg::Contacts>("/stage3/contacts",rclcpp::SensorDataQoS(),treeCallback<ros_gz_interfaces::msg::Contacts::SharedPtr>(this->config().blackboard,[this](ros_gz_interfaces::msg::Contacts::SharedPtr m){
      bool left=false,right=false;for(const auto &c:m->contacts){auto names=c.collision1.name+" "+c.collision2.name;const auto spec=kitchenPayload(node_);const std::string expected=spec.enabled?spec.target_class:"workpiece";if(names.find(expected)==std::string::npos||c.positions.empty())continue;left=left||names.find("finger_left")!=std::string::npos;right=right||names.find("finger_right")!=std::string::npos;}
      if(left&&right){
        std::lock_guard<std::mutex> lock(contact_mutex_);
        last_bilateral_contact_=rclcpp::Time(m->header.stamp);
        if(use_contact_source_window_)
          bilateral_contact_window_.update(last_bilateral_contact_.nanoseconds());
      }
    }));
  }
}

BT::PortsList NavigateToPoseAction::providedPorts()
{
  return {
    BT::InputPort<geometry_msgs::msg::PoseStamped>("pose"),
    BT::InputPort<bool>("require_hold",false,"Stage3 cancel transport if bilateral contact is lost"),
    BT::InputPort<double>("approach_distance", 0.35, "Space to turn before parking"),
    BT::InputPort<bool>("approach_only", false, "Leave final docking to visual feedback"),
    BT::InputPort<std::string>("phase"),
    BT::InputPort<std::string>("step"),
    BT::InputPort<int>("step_index")
  };
}

BT::NodeStatus NavigateToPoseAction::onStart()
{
  getInput("require_hold",require_hold_);
  reported_contact_reordering_=false;
  goal_sent_ = false;
  result_received_ = false;
  goal_handle_ = nullptr;
  result_ = nullptr;

  std::string phase = "UNKNOWN_PHASE";
  std::string step = "UNKNOWN_STEP";
  step_idx_ = 0;
  getInput("phase", phase);
  getInput("step", step);
  getInput("step_index", step_idx_);

  updateBlackboardFeedback(config().blackboard, phase, step, step_idx_);

  geometry_msgs::msg::PoseStamped target_pose;
  if (!getInput("pose", target_pose)) {
    reportFailure(config().blackboard, "Missing input port 'pose'", step_idx_);
    return BT::NodeStatus::FAILURE;
  }

  if (!client_->wait_for_action_server(std::chrono::seconds(5))) {
    reportFailure(config().blackboard, "NavigateToPose action server not available", step_idx_);
    return BT::NodeStatus::FAILURE;
  }

  // Optional final-demo profile is acknowledged while stationary BEFORE any
  // loaded Nav2 goal; asynchronous feedback cannot establish this ordering.
  if (require_hold_ && node_->get_parameter_or<bool>("continuous_loaded_profile_required",false)
      && kitchenPayload(node_).target_class == "mustard_bottle") {
    auto prepare = node_->create_client<std_srvs::srv::Trigger>("/continuous/prepare_loaded_navigation");
    if (!prepare->wait_for_service(std::chrono::seconds(3))) {
      reportFailure(config().blackboard,"Loaded navigation profile service unavailable",step_idx_);
      return BT::NodeStatus::FAILURE;
    }
    auto pending=prepare->async_send_request(std::make_shared<std_srvs::srv::Trigger::Request>());
    if(pending.wait_for(std::chrono::seconds(10))!=std::future_status::ready) {
      reportFailure(config().blackboard,"Loaded navigation profile acknowledgement timeout; no goal sent",step_idx_);
      return BT::NodeStatus::FAILURE;
    }
    const auto reply=pending.get();
    navEvidence(node_,{{"event","loaded_profile_ack"},{"success",reply->success},{"message",reply->message}});
    if(!reply->success) {reportFailure(config().blackboard,reply->message,step_idx_);return BT::NodeStatus::FAILURE;}
  }

  // Turn outside the table's footprint before the final straight approach.
  // A point planner can otherwise arrive sideways at a valid parking pose,
  // where the rectangular base cannot rotate without sweeping into the table.
  parking_pose_ = target_pose;
  const auto & q = target_pose.pose.orientation;
  const double yaw = std::atan2(2.0 * (q.w * q.z + q.x * q.y),
      1.0 - 2.0 * (q.y * q.y + q.z * q.z));
  double approach_distance = 0.35;
  getInput("approach_distance", approach_distance);
  target_pose.pose.position.x -= approach_distance * std::cos(yaw);
  target_pose.pose.position.y -= approach_distance * std::sin(yaw);
  approach_pending_ = approach_distance > 0.0;
  sendGoal(target_pose);
  return BT::NodeStatus::RUNNING;
}

void NavigateToPoseAction::sendGoal(const geometry_msgs::msg::PoseStamped & pose)
{
  result_received_ = false;
  result_ = nullptr;
  goal_handle_ = nullptr;
  auto goal = NavigateToPose::Goal();
  goal.pose = pose;
  goal.pose.header.stamp = node_->now();
  RCLCPP_INFO(node_->get_logger(),
      "NavigateToPoseAction: Sending %s goal to (%.2f, %.2f) frame=%s yaw=%.6f",
      approach_pending_ ? "approach" : "parking", pose.pose.position.x, pose.pose.position.y,pose.header.frame_id.c_str(),std::atan2(2*(pose.pose.orientation.w*pose.pose.orientation.z+pose.pose.orientation.x*pose.pose.orientation.y),1-2*(pose.pose.orientation.y*pose.pose.orientation.y+pose.pose.orientation.z*pose.pose.orientation.z)));

  navEvidence(node_,{{"event","goal_sent"},{"require_hold",require_hold_},{"frame",pose.header.frame_id},{"position",{pose.pose.position.x,pose.pose.position.y,pose.pose.position.z}},{"orientation_xyzw",{pose.pose.orientation.x,pose.pose.orientation.y,pose.pose.orientation.z,pose.pose.orientation.w}}});
  auto send_goal_options = rclcpp_action::Client<NavigateToPose>::SendGoalOptions();
  send_goal_options.goal_response_callback =
    treeCallback<const GoalHandleNav::SharedPtr &>(this->config().blackboard,[this](const GoalHandleNav::SharedPtr & goal_handle) {
      if (!goal_handle) {
        RCLCPP_ERROR(node_->get_logger(), "NavigateToPoseAction: Goal was rejected by server");
        this->result_ = nullptr;
        this->result_received_ = true;
      } else {
        RCLCPP_INFO(node_->get_logger(), "NavigateToPoseAction: Goal accepted by server");
        this->goal_handle_ = goal_handle;navEvidence(node_,{{"event","goal_accepted"},{"require_hold",require_hold_},{"goal_id",goal_handle->get_goal_id()}});
      }
    });

  send_goal_options.result_callback =
    treeCallback<const GoalHandleNav::WrappedResult &>(this->config().blackboard,[this](const GoalHandleNav::WrappedResult & result) {
      navEvidence(node_,{{"event","result"},{"require_hold",require_hold_},{"result_code",static_cast<int>(result.code)},{"goal_id",result.goal_id}});
      if (result.code == rclcpp_action::ResultCode::SUCCEEDED) {
        this->result_ = result.result;
      } else {
        this->result_ = nullptr;
        RCLCPP_ERROR(node_->get_logger(), "NavigateToPoseAction: Navigation failed with code %d",
          static_cast<int>(result.code));
      }
      this->result_received_ = true;
    });

  client_->async_send_goal(goal, send_goal_options);
  goal_sent_ = true;

}

BT::NodeStatus NavigateToPoseAction::onRunning()
{
  if(require_hold_) {
    const auto now=node_->now();
    std::optional<std::int64_t> fresh;
    double age;
    {
      std::lock_guard<std::mutex> lock(contact_mutex_);
      age=(now-last_bilateral_contact_).seconds();
      if(use_contact_source_window_)
        fresh=bilateral_contact_window_.newestFresh(now.nanoseconds());
    }
    const bool last_valid=std::isfinite(age) && age>=-.020 && age<=.5;
    if(use_contact_source_window_ && fresh && !last_valid && !reported_contact_reordering_){
      navEvidence(node_,{{"event","bilateral_contact_source_reordering"},
        {"decision_ros_ns",now.nanoseconds()},{"latest_received_age_s",age},
        {"selected_bilateral_source_ns",*fresh},{"selected_age_s",(now.nanoseconds()-*fresh)*1.e-9},
        {"class",kitchenPayload(node_).target_class}});
      reported_contact_reordering_=true;
    }
    if(!(use_contact_source_window_ ? fresh.has_value() : last_valid)){
      RCLCPP_ERROR(node_->get_logger(),
        "Stage3 contact watchdog age %.6f s (20ms future/500ms stale limits, source window %d)",
        age,use_contact_source_window_);
      onHalted();
      reportFailure(config().blackboard,"Stage3 transport lost fresh bilateral contact",step_idx_);
      return BT::NodeStatus::FAILURE;
    }
  }
  if (result_received_) {
    if (result_) {
      if (approach_pending_) {
        approach_pending_ = false;
        bool approach_only = false;
        getInput("approach_only", approach_only);
        if (!approach_only) {
          sendGoal(parking_pose_);
          return BT::NodeStatus::RUNNING;
        }
      }
      RCLCPP_INFO(node_->get_logger(), "NavigateToPoseAction: Goal reached.");
      return BT::NodeStatus::SUCCESS;
    } else {
      reportFailure(config().blackboard, "Navigation goal was aborted or rejected", step_idx_);
      return BT::NodeStatus::FAILURE;
    }
  }

  return BT::NodeStatus::RUNNING;
}

void NavigateToPoseAction::onHalted()
{
  if (goal_handle_ && !result_received_) {
    RCLCPP_INFO(node_->get_logger(), "NavigateToPoseAction: Halted. Canceling active goal.");
    client_->async_cancel_goal(goal_handle_);
  }
}

}  // namespace pick_place_orchestrator
