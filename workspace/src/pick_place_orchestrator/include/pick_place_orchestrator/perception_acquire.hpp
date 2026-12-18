#pragma once
#include <deque>
#include <thread>
#include <atomic>
#include <chrono>
#include <rclcpp/executors/single_threaded_executor.hpp>
#include "pick_place_orchestrator/behavior_tree_nodes.hpp"
#include "std_msgs/msg/string.hpp"
#include <mutex>
#include <cmath>
#include <cstdint>
#include <sensor_msgs/msg/joint_state.hpp>
#include <ros_gz_interfaces/msg/contacts.hpp>
namespace pick_place_orchestrator {
class PerceptionAcquire : public BT::StatefulActionNode {
public:
 PerceptionAcquire(const std::string &,const BT::NodeConfig &);
 ~PerceptionAcquire() override;
 static BT::PortsList providedPorts();
 BT::NodeStatus onStart() override;
 BT::NodeStatus onRunning() override;
 void onHalted() override;
 void startRequest();
private:
 void subscribeToResults();
 void stopObservationDispatcher();
 rclcpp::Node::SharedPtr node_;
 rclcpp::Subscription<std_msgs::msg::String>::SharedPtr sub_;
 rclcpp::Publisher<std_msgs::msg::String>::SharedPtr request_;
 rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr accepted_;
 std::shared_ptr<MissionTransforms> transforms_;
 rclcpp::CallbackGroup::SharedPtr observation_callbacks_;
 std::unique_ptr<rclcpp::executors::SingleThreadedExecutor> observation_executor_;
 std::atomic_bool observation_stop_{false};
 std::thread observation_thread_;
 std::mutex mutex_;
 std::string latest_,reason_,request_id_;
 struct BufferedObservation {
   std::string text;
   uint64_t sequence;
   int64_t receive_steady_ns,receive_ros_ns;
 };
 std::deque<BufferedObservation> buffered_observations_;
 bool buffered_close_=false;
 unsigned timing_rejections_=0, request_retries_=0;
 uint64_t received_sequence_{0},last_trace_sequence_{0};
 int64_t received_steady_ns_{0}, received_ros_ns_{0};
 rclcpp::Time start_,last_stamp_;
 geometry_msgs::msg::PoseStamped previous_;
 int consistent_{0};
};
class PlanGrasp : public BT::StatefulActionNode {
public:
 PlanGrasp(const std::string &,const BT::NodeConfig &);
 static BT::PortsList providedPorts();
 BT::NodeStatus onStart() override;
 BT::NodeStatus onRunning() override;
 void onHalted() override;
private:
 rclcpp::Node::SharedPtr node_;
 std::shared_ptr<moveit::planning_interface::MoveGroupInterface> group_;
 std::future<bool> future_;
};
class PlanKitchenGrasp : public BT::StatefulActionNode {
public:
 PlanKitchenGrasp(const std::string &,const BT::NodeConfig &);
 static BT::PortsList providedPorts();
 BT::NodeStatus onStart() override; BT::NodeStatus onRunning() override; void onHalted() override;
private:
 rclcpp::Node::SharedPtr node_;std::shared_ptr<moveit::planning_interface::MoveGroupInterface> group_;std::future<bool> future_;std::vector<std::string> joints_;
 std::string lift_via_joints_;
 moveit_msgs::msg::RobotTrajectory checked_grasp_trajectory_;
 std::atomic_bool pickup_plan_halt_{false};
 bool preview_only_=false;
 geometry_msgs::msg::PoseStamped chosen_preview_;
 double selected_contact_width_=0.,selected_closing_position_=0.;
};
class ToolOffset : public BT::SyncActionNode {
public:
 ToolOffset(const std::string &,const BT::NodeConfig &);
 static BT::PortsList providedPorts(){return {BT::InputPort<double>("backoff",.18,"Tool-Z backoff for isolated observation"),BT::InputPort<double>("up",.06,"World-Z observation clearance"),BT::OutputPort<geometry_msgs::msg::PoseStamped>("pose")};}
 BT::NodeStatus tick() override;
private: rclcpp::Node::SharedPtr node_;std::shared_ptr<moveit::planning_interface::MoveGroupInterface> group_;
};
class GripAlignment : public BT::StatefulActionNode {
public:
 GripAlignment(const std::string &,const BT::NodeConfig &);
 static BT::PortsList providedPorts(){return {BT::InputPort<std::string>("phase",std::string("PICK_PHASE"),"Task phase"),BT::InputPort<std::string>("step",std::string("GRIP_ALIGN"),"Feedback step"),BT::InputPort<int>("step_index",4,"Task step index"),BT::InputPort<double>("center_tolerance",.003,"Maximum measured jaw centre error"),BT::InputPort<double>("timeout",15.,"Simulation seconds for closed-loop centering")};}
 BT::NodeStatus onStart() override;
 BT::NodeStatus onRunning() override;
 void onHalted() override {}
private:
 rclcpp::Node::SharedPtr node_;
 rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr sub_;
 std::mutex mutex_;double left_{NAN},right_{NAN},speed_{1.};
 rclcpp::Time stamp_{0,0,RCL_ROS_TIME},start_{0,0,RCL_ROS_TIME},good_{0,0,RCL_ROS_TIME};
};
class HoldMeasuredArm : public BT::SyncActionNode {
public:
 HoldMeasuredArm(const std::string &,const BT::NodeConfig &);
 static BT::PortsList providedPorts(){return {BT::InputPort<std::string>("group",std::string("robot_arm"),"Measured zero-motion hold group: robot_arm or hand")};}
 BT::NodeStatus tick() override;
private:
 rclcpp::Node::SharedPtr node_;
 std::shared_ptr<moveit::planning_interface::MoveGroupInterface> group_;
};
class PlanPlace : public BT::StatefulActionNode {
public:
 PlanPlace(const std::string &,const BT::NodeConfig &);
 static BT::PortsList providedPorts();
 BT::NodeStatus onStart() override;
 BT::NodeStatus onRunning() override;
 void onHalted() override;
private:
 rclcpp::Node::SharedPtr node_;
 std::shared_ptr<moveit::planning_interface::MoveGroupInterface> group_;
 std::shared_ptr<MissionTransforms> transforms_;
 std::future<bool> future_;
 std::string joints_;
 std::vector<double> checked_opening_;
 moveit_msgs::msg::RobotTrajectory transfer_;
 double offset_{0};
 geometry_msgs::msg::PoseStamped release_,clearance_,withdraw_;
};
class SupportContact : public BT::SyncActionNode {
public:
 SupportContact(const std::string &,const BT::NodeConfig &);
 static BT::PortsList providedPorts();
 BT::NodeStatus tick() override;
private:rclcpp::Node::SharedPtr node_;
};
class RequireFingerContacts : public BT::StatefulActionNode {
public:
 RequireFingerContacts(const std::string &,const BT::NodeConfig &);
 static BT::PortsList providedPorts(){return {BT::InputPort<bool>("require_floor",false,"Require fresh workpiece/container bottom contact"),BT::InputPort<int>("step_index",5,"Reported failure step"),BT::OutputPort<bool>("floor_contact"),BT::OutputPort<double>("supported_center_z")};}
 BT::NodeStatus onStart() override;
 BT::NodeStatus onRunning() override;
 void onHalted() override {}
private:
 rclcpp::Node::SharedPtr node_;
 rclcpp::Subscription<ros_gz_interfaces::msg::Contacts>::SharedPtr sub_;
 std::mutex mutex_;
 bool both_{false},floor_{false};
 rclcpp::Time received_,source_,start_,good_since_;
};

}

#include <std_srvs/srv/trigger.hpp>
#include <rcl_interfaces/srv/set_parameters.hpp>
namespace pick_place_orchestrator {
class RelocalizeDock : public BT::StatefulActionNode {
public:
 RelocalizeDock(const std::string &,const BT::NodeConfig &);
 static BT::PortsList providedPorts(){return {BT::InputPort<bool>("precision",false,"Sensor-feedback bounded final docking"),BT::InputPort<bool>("pickup",false,"Sensor-feedback validated pickup observation docking"),BT::InputPort<geometry_msgs::msg::PoseStamped>("selected_pickup_pose")};}
 BT::NodeStatus onStart() override;
 BT::NodeStatus onRunning() override;
 void onHalted() override;
private:
 rclcpp::Node::SharedPtr node_;
 rclcpp::Client<std_srvs::srv::Trigger>::SharedPtr client_;
 rclcpp::Client<std_srvs::srv::Trigger>::SharedFuture future_;
 rclcpp::Time start_,settle_;
 bool accepted_{false};
 bool precision_{false};
 bool pickup_{false};
 bool setting_pickup_{false};
 void retirePickupParameter();
 rclcpp::CallbackGroup::SharedPtr pickup_parameter_group_;
 std::unique_ptr<rclcpp::executors::SingleThreadedExecutor> pickup_parameter_executor_;
 rclcpp::Client<rcl_interfaces::srv::SetParameters>::SharedPtr pose_client_;
 int64_t pickup_parameter_request_id_{-1};
 std::chrono::steady_clock::time_point pickup_parameter_sent_;
 rclcpp::Client<rcl_interfaces::srv::SetParameters>::SharedFuture pose_future_;
};
}
