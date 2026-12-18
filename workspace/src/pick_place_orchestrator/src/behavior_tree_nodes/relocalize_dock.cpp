#include "pick_place_orchestrator/perception_acquire.hpp"

#include <cmath>
#include <cstdlib>
#include <string_view>

namespace pick_place_orchestrator {
RelocalizeDock::RelocalizeDock(const std::string &name,const BT::NodeConfig &cfg)
: BT::StatefulActionNode(name,cfg),node_(cfg.blackboard->get<rclcpp::Node::SharedPtr>("node")),
  start_(0,0,RCL_ROS_TIME),settle_(0,0,RCL_ROS_TIME)
{
  const char * option = std::getenv("MIE1075_R5_DOCK_PARAM_ISOLATION");
  if (option && std::string_view(option) == "1") {
    pickup_parameter_group_ = node_->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive,false);
    pickup_parameter_executor_ = std::make_unique<rclcpp::executors::SingleThreadedExecutor>();
    pickup_parameter_executor_->add_callback_group(pickup_parameter_group_,node_->get_node_base_interface());
    pose_client_ = node_->create_client<rcl_interfaces::srv::SetParameters>(
      "/stage3_laser_docking/set_parameters",rclcpp::ServicesQoS(),pickup_parameter_group_);
  } else {
    pose_client_ = node_->create_client<rcl_interfaces::srv::SetParameters>(
      "/stage3_laser_docking/set_parameters");
  }
}

BT::NodeStatus RelocalizeDock::onStart()
{
  getInput("precision",precision_);
  getInput("pickup",pickup_);
  client_ = node_->create_client<std_srvs::srv::Trigger>(
    pickup_ ? "/stage3/precise_pickup" : (precision_ ? "/stage3/precise_dock" : "/stage3/relocalize_dock"));
  updateBlackboardFeedback(config().blackboard,pickup_?"PICK_PHASE":"PLACE_PHASE",
    pickup_?"PRECISION_PICKUP":(precision_?"PRECISION_DOCK":"LOCALIZE_DOCK"),pickup_?3:9);
  accepted_ = false;
  setting_pickup_ = false;
  start_ = node_->now();
  if (!client_->wait_for_service(std::chrono::seconds(2))) {
    reportFailure(config().blackboard,"Stage3 laser docking service unavailable",9);
    return BT::NodeStatus::FAILURE;
  }

  geometry_msgs::msg::PoseStamped pose;
  if (pickup_ && getInput("selected_pickup_pose",pose)) {
    const auto & q = pose.pose.orientation;
    const double yaw = std::atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z));
    if (pose.header.frame_id != "map" || !std::isfinite(yaw) ||
      !std::isfinite(pose.pose.position.x) || !std::isfinite(pose.pose.position.y) ||
      !pose_client_->wait_for_service(std::chrono::seconds(2))) {
      reportFailure(config().blackboard,"Invalid selected pickup pose or unavailable parameters",3);
      return BT::NodeStatus::FAILURE;
    }
    auto request = std::make_shared<rcl_interfaces::srv::SetParameters::Request>();
    request->parameters.push_back(rclcpp::Parameter("pickup_dock_pose",
      std::vector<double>{pose.pose.position.x,pose.pose.position.y,yaw}).to_parameter_msg());
    retirePickupParameter();
    pickup_parameter_sent_=std::chrono::steady_clock::now();
    auto handle=pose_client_->async_send_request(request);
    pickup_parameter_request_id_=handle.request_id;
    pose_future_=handle.future.share();
    setting_pickup_=true;
    RCLCPP_INFO(node_->get_logger(),
      "R5_PICKUP_PARAMETER event=send seq=%ld isolated=%d source_ros_ns=%ld pose=[%.9f,%.9f,%.9f]",
      static_cast<long>(pickup_parameter_request_id_),bool(pickup_parameter_executor_),
      static_cast<long>(node_->now().nanoseconds()),pose.pose.position.x,pose.pose.position.y,yaw);
  } else {
    future_ = client_->async_send_request(std::make_shared<std_srvs::srv::Trigger::Request>());
  }
  return BT::NodeStatus::RUNNING;
}

BT::NodeStatus RelocalizeDock::onRunning()
{
  const double elapsed = (node_->now()-start_).seconds();
  if (setting_pickup_ && elapsed > 5.) {
    RCLCPP_WARN(node_->get_logger(),"R5_PICKUP_PARAMETER event=consumer_timeout seq=%ld elapsed_wall_s=%.6f elapsed_ros_s=%.6f",
      static_cast<long>(pickup_parameter_request_id_),
      std::chrono::duration<double>(std::chrono::steady_clock::now()-pickup_parameter_sent_).count(),elapsed);
    retirePickupParameter();
    reportFailure(config().blackboard,"Stage3 alternate pickup parameter acknowledgement timeout",9);
    return BT::NodeStatus::FAILURE;
  }
  if (elapsed > ((precision_||pickup_)?300:10)) {
    reportFailure(config().blackboard,"Stage3 laser docking timeout",9);
    return BT::NodeStatus::FAILURE;
  }
  if (setting_pickup_) {
    if (pickup_parameter_executor_)pickup_parameter_executor_->spin_some(std::chrono::milliseconds(1));
    if ((node_->now()-start_).seconds()>5.)return BT::NodeStatus::RUNNING;
    if (pose_future_.wait_for(std::chrono::seconds(0)) != std::future_status::ready) {
      return BT::NodeStatus::RUNNING;
    }
    const auto reply = pose_future_.get();
    const auto sequence=pickup_parameter_request_id_;
    pickup_parameter_request_id_=-1;
    RCLCPP_INFO(node_->get_logger(),"R5_PICKUP_PARAMETER event=ack seq=%ld elapsed_wall_s=%.6f elapsed_ros_s=%.6f",
      static_cast<long>(sequence),
      std::chrono::duration<double>(std::chrono::steady_clock::now()-pickup_parameter_sent_).count(),
      (node_->now()-start_).seconds());
    if (reply->results.size() != 1 || !reply->results.front().successful) {
      reportFailure(config().blackboard,"Docking rejected selected pickup pose",3);
      return BT::NodeStatus::FAILURE;
    }
    future_ = client_->async_send_request(std::make_shared<std_srvs::srv::Trigger::Request>());
    setting_pickup_ = false;
    RCLCPP_INFO(node_->get_logger(),"R5_PICKUP_PARAMETER event=motion_trigger_send seq=%ld",
      static_cast<long>(sequence));
  }
  if (!accepted_ && future_.wait_for(std::chrono::seconds(0)) == std::future_status::ready) {
    auto result = future_.get();
    if (!result->success) {
      reportFailure(config().blackboard,"Stage3 laser docking: "+result->message,9);
      return BT::NodeStatus::FAILURE;
    }
    accepted_ = true;
    settle_ = node_->now();
  }
  return accepted_ && (node_->now()-settle_).seconds()>2 ?
    BT::NodeStatus::SUCCESS : BT::NodeStatus::RUNNING;
}
void RelocalizeDock::retirePickupParameter()
{
  if (pickup_parameter_request_id_>=0) {
    pose_client_->remove_pending_request(pickup_parameter_request_id_);
    pickup_parameter_request_id_=-1;
  }
}
void RelocalizeDock::onHalted()
{
  retirePickupParameter();
}
}
