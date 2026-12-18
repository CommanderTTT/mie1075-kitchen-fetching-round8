#pragma once
#include "pick_place_orchestrator/behavior_tree_nodes.hpp"
#include <nav2_msgs/action/back_up.hpp>
#include <ros_gz_interfaces/msg/contacts.hpp>
#include <mutex>
namespace pick_place_orchestrator {
class BackUpLoaded : public BT::StatefulActionNode {
 using Action=nav2_msgs::action::BackUp;using Handle=rclcpp_action::ClientGoalHandle<Action>;
 rclcpp::Node::SharedPtr node_;rclcpp_action::Client<Action>::SharedPtr client_;rclcpp::Subscription<ros_gz_interfaces::msg::Contacts>::SharedPtr contacts_;std::mutex mutex_;rclcpp::Time contact_{0,0,RCL_ROS_TIME},start_{0,0,RCL_ROS_TIME};std::shared_future<Handle::SharedPtr> goal_;std::shared_future<Handle::WrappedResult> result_;Handle::SharedPtr handle_;double distance_=0.,speed_=0.;
public:
 BackUpLoaded(const std::string&,const BT::NodeConfig&);
 static BT::PortsList providedPorts(){return {BT::InputPort<double>("distance",.15,"Bounded pickup clearance retreat"),BT::InputPort<double>("speed",.05,"Within existing navigation limits")};}
 BT::NodeStatus onStart()override;BT::NodeStatus onRunning()override;void onHalted()override;
};
}
