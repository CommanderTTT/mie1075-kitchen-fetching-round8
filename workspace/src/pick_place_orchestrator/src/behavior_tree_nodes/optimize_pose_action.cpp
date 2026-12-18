#include "pick_place_orchestrator/behavior_tree_nodes.hpp"
#include "base_placement_optimizer/local_optimizer_receipt.hpp"
#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <nlohmann/json.hpp>
#include <string_view>

namespace pick_place_orchestrator
{

OptimizePoseAction::OptimizePoseAction(const std::string & name, const BT::NodeConfig & config)
: BT::StatefulActionNode(name, config)
{
  node_ = config.blackboard->get<rclcpp::Node::SharedPtr>("node");
  if (!node_) {
    throw std::runtime_error("OptimizePoseAction: Could not find 'node' on blackboard");
  }
  (void)config.blackboard->get("optimizer_callback_client", client_);
  (void)config.blackboard->get("optimizer_receipt_client", receipt_client_);
  if (!client_) {
    client_ = rclcpp_action::create_client<OptimizePlacement>(node_, "optimize_placement");
  }
}

BT::PortsList OptimizePoseAction::providedPorts()
{
  return {
    BT::InputPort<geometry_msgs::msg::PoseStamped>("pose"),
    BT::InputPort<bool>("local_manipulation", false, "Optimize from a fresh observed target"),
    BT::InputPort<int>("exclude_candidate", -1, "Previously rejected operating candidate"),
    BT::InputPort<std::string>("phase"),
    BT::InputPort<std::string>("step"),
    BT::InputPort<int>("step_index"),
    BT::OutputPort<geometry_msgs::msg::PoseStamped>("optimized_pose"),
    BT::OutputPort<bool>("reposition_required"),
    BT::OutputPort<std::vector<geometry_msgs::msg::PoseStamped>>("preview_poses"),
    BT::OutputPort<std::vector<int32_t>>("preview_candidate_ids"),
    BT::OutputPort<int>("selected_candidate")
  };
}

BT::NodeStatus OptimizePoseAction::onStart()
{
  pending_.reset();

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

  bool local = false;
  getInput("local_manipulation", local);
  if(node_->get_parameter_or<bool>("continuous_mode",false) && !local){
    // Known static work-surface docking is a navigation goal, not a runtime
    // object localization. Nav2 must plan/check the actual path; fresh RGB-D
    // and connected arm collision checks follow arrival. No GT or cache used.
    const auto dock=node_->get_parameter(phase=="PLACE_PHASE"?"continuous_dock_pose":"continuous_pickup_dock_pose").as_double_array();
    if(dock.size()!=3 || !std::all_of(dock.begin(),dock.end(),[](double v){return std::isfinite(v);}))return BT::NodeStatus::FAILURE;
    geometry_msgs::msg::PoseStamped pose;pose.header.frame_id="map";pose.header.stamp=node_->now();pose.pose.position.x=dock[0];pose.pose.position.y=dock[1];pose.pose.orientation.z=std::sin(dock[2]/2);pose.pose.orientation.w=std::cos(dock[2]/2);setOutput("optimized_pose",pose);RCLCPP_INFO(node_->get_logger(),"Continuous known-surface Nav2 goal %.3f %.3f %.3f; actual navigation and fresh perception remain required",dock[0],dock[1],dock[2]);return BT::NodeStatus::SUCCESS;
  }

  // The nominal station has already passed precision docking. A single
  // IK endpoint is insufficient evidence to move before a full grasp check.
  const char *use_diverse=std::getenv("MIE1075_R5_DIVERSE_BASE");
  if(local && step=="SELECT_PICKUP_BASE" &&
     use_diverse && std::string_view(use_diverse)=="1"){
    geometry_msgs::msg::PoseStamped current;
    const auto dock=node_->get_parameter("continuous_pickup_dock_pose").as_double_array();
    if(dock.size()==3 &&
        config().blackboard->get("optimized_pick_base_pose",current) &&
        current.header.frame_id=="map"){
      const auto &p=current.pose.position;
      const auto &q=current.pose.orientation;
      const double yaw=std::atan2(2.*(q.w*q.z+q.x*q.y), 1.-2.*(q.y*q.y+q.z*q.z));
      const double xy=std::hypot(p.x-dock[0],p.y-dock[1]);
      const double heading=std::abs(std::remainder(yaw-dock[2],2.*M_PI));
      const double age=(node_->now()-rclcpp::Time(current.header.stamp)).seconds();
      if(xy<=.025 && heading<=.025 && age>=0. && age<=.5){
        setOutput("optimized_pose",current);
        setOutput("selected_candidate",0);
        setOutput("reposition_required",false);
        RCLCPP_INFO(node_->get_logger(),"R5_NOMINAL_BASE_FIRST xy %.6f yaw %.6f age %.6f; complete grasp validation follows",xy,heading,age);
        return BT::NodeStatus::SUCCESS;
      }
    }
  }

  RCLCPP_INFO(node_->get_logger(),
      "OptimizePoseAction: Requesting optimization for target pose in frame %s",
    target_pose.header.frame_id.c_str());

  if (!client_->wait_for_action_server(std::chrono::seconds(5))) {
    reportFailure(config().blackboard, "OptimizePlacement action server not available", step_idx_);
    return BT::NodeStatus::FAILURE;
  }

  auto goal = OptimizePlacement::Goal();
  goal.target_pose = target_pose;
  goal.local_manipulation = local;
  if (local) {
    goal.target_class = node_->get_parameter("kitchen_target_class").as_string();
    int excluded = -1;
    getInput("exclude_candidate", excluded);
    goal.has_excluded_candidate = excluded >= 0;
    goal.excluded_candidate = excluded;
    goal.nominal_dock_pose = node_->get_parameter("continuous_pickup_dock_pose").as_double_array();
  }
  pending_ = std::make_shared<PendingOptimization>();
  optimization_started_ = std::chrono::steady_clock::now();
  local_receipt_path_.clear();
  if (local) {
    const auto identity=base_placement_optimizer::local_receipt::nanos(optimization_started_);
    local_receipt_path_=base_placement_optimizer::local_receipt::location(identity);
    if (receipt_client_ || !local_receipt_path_.empty()) {
      goal.request_id=identity;
      receipt_reads_=0;
      receipt_poll_=optimization_started_+std::chrono::milliseconds(700);
      local_receipt_poll_=optimization_started_+std::chrono::milliseconds(700);
    }
  }
  goal_ = std::make_shared<const OptimizePlacement::Goal>(goal);
  const auto request = pending_;
  std::weak_ptr<rclcpp_action::Client<OptimizePlacement>> client = client_;
  const auto clock=node_->get_clock();
  const auto logger=node_->get_logger();
  const auto started=optimization_started_;
  const auto req_ns=std::chrono::duration_cast<std::chrono::nanoseconds>(started.time_since_epoch()).count();
  const auto trace=[clock,logger,started,req_ns,step,cls=goal.target_class](
      const char * event,const std::string & uuid,int code){
    const nlohmann::json row={{"event",event},{"request_id",req_ns},{"uuid",uuid},{"step",step},
        {"object_class",cls},{"ros_ns",clock->now().nanoseconds()},{"code",code},
        {"wall_s",std::chrono::duration<double>(std::chrono::steady_clock::now()-started).count()}};
    RCLCPP_INFO(logger,"R5_BASE_ACTION %s",row.dump().c_str());
  };
  auto send_goal_options = rclcpp_action::Client<OptimizePlacement>::SendGoalOptions();
  send_goal_options.goal_response_callback =
    [request,client,trace](const GoalHandleOptimize::SharedPtr & handle) {
      trace("ack_callback",handle ? rclcpp_action::to_string(handle->get_goal_id()) : "",int(bool(handle)));
      bool cancel = false;
      {
        const std::lock_guard<std::mutex> guard(request->mutex);
        request->handle = handle;
        if (!handle) request->finished = true;
        cancel = request->cancelled && handle;
      }
      if (cancel) {
        if (const auto alive = client.lock()) {
          try {
            alive->async_cancel_goal(handle);
          } catch (const rclcpp_action::exceptions::UnknownGoalHandleError &) {
            // The rejected or completed goal no longer needs cancellation.
          }
        }
      }
    };

  send_goal_options.result_callback =
    [request,trace](const GoalHandleOptimize::WrappedResult & response) {
      trace("result_received",rclcpp_action::to_string(response.goal_id),int(response.code));
      const std::lock_guard<std::mutex> guard(request->mutex);
      if (request->cancelled) return;
      request->result = response.result;
      request->action_succeeded = request->handle && response.goal_id==request->handle->get_goal_id() &&
        response.code == rclcpp_action::ResultCode::SUCCEEDED;
      request->finished = true;
    };

  trace("send","",0);
  client_->async_send_goal(*goal_, send_goal_options);
  return BT::NodeStatus::RUNNING;
}

BT::NodeStatus OptimizePoseAction::onRunning()
{
  std::shared_ptr<OptimizePlacement::Result> result;
  bool finished = false;
  bool action_succeeded = false;
  {
    const std::lock_guard<std::mutex> guard(pending_->mutex);
    finished = pending_->finished;
    result = pending_->result;
    action_succeeded = pending_->action_succeeded;
  }
  const auto now=std::chrono::steady_clock::now();
  if (!finished && goal_ && goal_->request_id && now-optimization_started_<std::chrono::seconds(8)) {
    if (!local_receipt_path_.empty() && now>=local_receipt_poll_) {
      local_receipt_poll_=now+std::chrono::milliseconds(125);
      result=base_placement_optimizer::local_receipt::read(local_receipt_path_,goal_->request_id,now);
      const auto received=std::chrono::steady_clock::now();
      if (result && received-optimization_started_<std::chrono::seconds(8)) {
        finished=true;
        action_succeeded=result->success;
        RCLCPP_INFO(node_->get_logger(),"R5_BASE_LOCAL_RECEIPT matched request=%lu wall_s=%.6f",
            static_cast<unsigned long>(goal_->request_id),
            std::chrono::duration<double>(received-optimization_started_).count());
      }
    }
    if (!finished && receipt_pending_ &&
        receipt_pending_->wait_for(std::chrono::milliseconds(0))==std::future_status::ready) {
      const auto response=receipt_pending_->get();
      receipt_pending_.reset();
      if (response->found && response->request_id==goal_->request_id) {
        result=std::make_shared<OptimizePlacement::Result>();
        result->success=response->success;
        result->error_reason=response->error_reason;
        result->base_pose=response->base_pose;
        result->manipulability_score=response->manipulability_score;
        result->path_distance=response->path_distance;
        result->composite_score=response->composite_score;
        result->selected_candidate=response->selected_candidate;
        result->preview_poses=response->preview_poses;
        result->preview_candidate_ids=response->preview_candidate_ids;
        finished=true;
        action_succeeded=response->success;
        RCLCPP_INFO(node_->get_logger(),"R5_BASE_RECEIPT matched request=%lu read=%d wall_s=%.6f",
            static_cast<unsigned long>(goal_->request_id),receipt_reads_,
            std::chrono::duration<double>(now-optimization_started_).count());
      }
    }
    if (receipt_pending_ && now>=receipt_inflight_until_) {
      receipt_client_->remove_pending_request(receipt_pending_->request_id);
      receipt_pending_.reset();
    }
    if (!finished && !receipt_pending_ && now>=receipt_poll_ && receipt_reads_<4 &&
        receipt_client_ && receipt_client_->service_is_ready()) {
      auto receipt=std::make_shared<Receipt::Request>();
      receipt->request_id=goal_->request_id;
      receipt_pending_.emplace(receipt_client_->async_send_request(receipt));
      ++receipt_reads_;
      RCLCPP_INFO(node_->get_logger(),"R5_BASE_RECEIPT service send request=%lu read=%d",
                  static_cast<unsigned long>(goal_->request_id),receipt_reads_);
      receipt_poll_=now+std::chrono::milliseconds(450);
      receipt_inflight_until_=now+std::chrono::milliseconds(850);
    }
  }
  if (!finished) {
    if (now-optimization_started_ > std::chrono::seconds(8)) {
      onHalted();
      reportFailure(config().blackboard,"Base placement optimization timed out",step_idx_);
      return BT::NodeStatus::FAILURE;
    }
    return BT::NodeStatus::RUNNING;
  }
  if (receipt_pending_) {
    receipt_client_->remove_pending_request(receipt_pending_->request_id);
    receipt_pending_.reset();
  }
  if (!action_succeeded || !result || !result->success) {
    const std::string reason = result ? result->error_reason : "Goal rejected or aborted";
    reportFailure(config().blackboard,"Optimization failed: "+reason,step_idx_);
    return BT::NodeStatus::FAILURE;
  }
  RCLCPP_INFO(node_->get_logger(),"OptimizePoseAction: Optimization succeeded.");
  setOutput("optimized_pose",result->base_pose);
  if (goal_->local_manipulation) {
    setOutput("preview_poses",result->preview_poses);
    setOutput("preview_candidate_ids",result->preview_candidate_ids);
    setOutput("selected_candidate",result->selected_candidate);
    const auto & dock = goal_->nominal_dock_pose;
    const auto & pose = result->base_pose.pose;
    const double yaw = std::atan2(2.*pose.orientation.w*pose.orientation.z,
      1.-2.*pose.orientation.z*pose.orientation.z);
    const bool reposition = std::hypot(pose.position.x-dock[0],pose.position.y-dock[1])>.005 ||
      std::abs(std::remainder(yaw-dock[2],2.*M_PI))>.01;
    setOutput("reposition_required",reposition);
    RCLCPP_INFO(node_->get_logger(),"Selected pickup pose requires redock: %s",reposition ? "yes" : "no");
  }
  return BT::NodeStatus::SUCCESS;
}

void OptimizePoseAction::onHalted()
{
  if (receipt_pending_) {
    receipt_client_->remove_pending_request(receipt_pending_->request_id);
    receipt_pending_.reset();
  }
  if (!pending_) {
    return;
  }
  GoalHandleOptimize::SharedPtr handle;
  {
    const std::lock_guard<std::mutex> guard(pending_->mutex);
    if (pending_->finished || pending_->cancelled) {
      return;
    }
    pending_->cancelled = true;
    handle = pending_->handle;
  }
  if (handle) {
    RCLCPP_INFO(node_->get_logger(),"OptimizePoseAction: Halted. Canceling active goal.");
    try {
      client_->async_cancel_goal(handle);
    } catch (const rclcpp_action::exceptions::UnknownGoalHandleError &) {
      // The goal finished between the local snapshot and cancellation.
    }
  }
}

}  // namespace pick_place_orchestrator
