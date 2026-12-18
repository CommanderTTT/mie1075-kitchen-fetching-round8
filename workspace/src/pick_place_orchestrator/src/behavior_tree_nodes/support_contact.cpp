#include "pick_place_orchestrator/tree_callback_lifetime.hpp"
#include "pick_place_orchestrator/planning_scene_reader.hpp"
#include "pick_place_orchestrator/kitchen_payload.hpp"
#include "pick_place_orchestrator/perception_acquire.hpp"
#include <moveit_msgs/srv/get_planning_scene.hpp>
#include <moveit_msgs/srv/get_state_validity.hpp>
#include <moveit_msgs/msg/planning_scene_components.hpp>
#include <algorithm>
namespace pick_place_orchestrator {
SupportContact::SupportContact(const std::string &name,const BT::NodeConfig &cfg):BT::SyncActionNode(name,cfg),node_(cfg.blackboard->get<rclcpp::Node::SharedPtr>("node")){}
BT::PortsList SupportContact::providedPorts(){return {BT::InputPort<bool>("enable",false,"Enable support contact only during initial lift"),BT::InputPort<bool>("wheel_floor_only",false,"Initialize only normal drive-wheel ground contacts"),BT::InputPort<bool>("include_caster_floor",false,"Opt-in normal caster-wheel floor support, no other link pairs")};}
BT::NodeStatus SupportContact::tick(){
 try {
  std::shared_ptr<PlanningSceneReader> reader;
  (void)config().blackboard->get("scene_reader", reader);
  moveit_msgs::msg::AllowedCollisionMatrix matrix;
  const bool enable=getInput<bool>("enable").value();const bool wheel_only=getInput<bool>("wheel_floor_only").value();
  if(enable){
   auto snapshot=readPlanningScene(node_,reader,"support_contact_acm_read",
     moveit_msgs::msg::PlanningSceneComponents::ALLOWED_COLLISION_MATRIX,2);
   if(!snapshot)throw std::runtime_error("ACM read failed after bounded retries");
   matrix=snapshot->allowed_collision_matrix;if(!wheel_only)config().blackboard->set("stage3_support_acm",matrix);
   auto index=[&matrix](const std::string &name){auto it=std::find(matrix.entry_names.begin(),matrix.entry_names.end(),name);if(it!=matrix.entry_names.end())return size_t(it-matrix.entry_names.begin());size_t n=matrix.entry_names.size();matrix.entry_names.push_back(name);for(auto &r:matrix.entry_values)r.enabled.push_back(false);moveit_msgs::msg::AllowedCollisionEntry row;row.enabled.resize(n+1,false);matrix.entry_values.push_back(row);return n;};
   if(wheel_only){auto floor=index("kitchen_floor");std::vector<std::string> wheels={"left_wheel_link","right_wheel_link"};if(getInput<bool>("include_caster_floor").value())for(auto name:{"fl_caster_wheel_link","fr_caster_wheel_link","bl_caster_wheel_link","br_caster_wheel_link"})wheels.emplace_back(name);for(const auto &name:wheels){auto wheel=index(name);matrix.entry_values[floor].enabled[wheel]=true;matrix.entry_values[wheel].enabled[floor]=true;}}
   else{auto payload=index(payloadId(node_)),support=index("pick_table__col");matrix.entry_values[payload].enabled[support]=true;matrix.entry_values[support].enabled[payload]=true;}
  }else{if(!config().blackboard->get("stage3_support_acm",matrix))throw std::runtime_error("no saved ACM");}
  moveit_msgs::msg::PlanningScene scene;scene.is_diff=true;scene.robot_state.is_diff=true;scene.allowed_collision_matrix=matrix;if(!applyPlanningSceneOnce(node_,reader,scene,"support_contact_acm_apply"))
   throw std::runtime_error("ACM apply rejected or not acknowledged");
  if(!enable){
   GetStateValidity::Request request;
   request.robot_state.is_diff = true;
   request.group_name = "robot_arm";
   auto response = checkSceneStateValidity(node_, reader, request, "lift_endpoint_state_validity",
     std::chrono::seconds(4));
   if (!response) throw std::runtime_error("Lift endpoint validity response unavailable");
   if (!response->valid) throw std::runtime_error("lift endpoint invalid after full collision restoration");
  }
  if(wheel_only){RCLCPP_INFO(node_->get_logger(),"Stage3 initialized normal drive-wheel ground contacts only");return BT::NodeStatus::SUCCESS;}
  RCLCPP_INFO(node_->get_logger(),"Stage3 payload-support contact allowance %s; arm/table and all other collisions preserved",enable?"enabled only for lift":"restored and current state validated");return BT::NodeStatus::SUCCESS;
 }catch(const std::exception &e){reportFailure(config().blackboard,std::string("Stage3 support contact: ")+e.what(),5);return BT::NodeStatus::FAILURE;}
}
RequireFingerContacts::RequireFingerContacts(const std::string &name,const BT::NodeConfig &cfg):BT::StatefulActionNode(name,cfg),node_(cfg.blackboard->get<rclcpp::Node::SharedPtr>("node")),received_(0,0,RCL_ROS_TIME),source_(0,0,RCL_ROS_TIME),start_(0,0,RCL_ROS_TIME),good_since_(0,0,RCL_ROS_TIME){
 sub_=node_->create_subscription<ros_gz_interfaces::msg::Contacts>("/stage3/contacts",rclcpp::SensorDataQoS(),treeCallback<ros_gz_interfaces::msg::Contacts::SharedPtr>(this->config().blackboard,[this](ros_gz_interfaces::msg::Contacts::SharedPtr msg){
  bool left=false,right=false,floor=false;
  for(const auto &c:msg->contacts){const auto names=c.collision1.name+" "+c.collision2.name;if(names.find(kitchenPayload(node_).contact_name)==std::string::npos||c.positions.empty())continue;left=left||names.find("finger_left")!=std::string::npos;right=right||names.find("finger_right")!=std::string::npos;floor=floor||(names.find("place_table")!=std::string::npos&&names.find("base_col")!=std::string::npos);}
  std::lock_guard<std::mutex> lock(mutex_);received_=node_->now();source_=rclcpp::Time(msg->header.stamp);both_=left&&right;floor_=floor;
 }));
}
BT::NodeStatus RequireFingerContacts::onStart(){start_=node_->now();good_since_=rclcpp::Time(0,0,RCL_ROS_TIME);return BT::NodeStatus::RUNNING;}
BT::NodeStatus RequireFingerContacts::onRunning(){
 const auto now=node_->now();std::lock_guard<std::mutex> lock(mutex_);
 const bool fresh=received_>=start_&&(now-received_).seconds()<.25&&(now-source_).seconds()>=0&&(now-source_).seconds()<.25;
 if(both_&&fresh&&(!getInput<bool>("require_floor").value()||floor_)){if(good_since_.nanoseconds()==0)good_since_=now;if((now-good_since_).seconds()>.2){if(config().output_ports.count("floor_contact")){setOutput("floor_contact",floor_);setOutput("supported_center_z",floor_?kitchenPayload(node_).supported_center:-1.);RCLCPP_INFO(node_->get_logger(),"Stage3 release support observation: floor_contact=%d",int(floor_));}RCLCPP_INFO(node_->get_logger(),"Stage3 fresh bilateral physical finger contact verified");return BT::NodeStatus::SUCCESS;}}else good_since_=rclcpp::Time(0,0,RCL_ROS_TIME);
 if((now-start_).seconds()>3.){reportFailure(config().blackboard,"Stage3 no stable fresh required contact; stop",getInput<int>("step_index").value());return BT::NodeStatus::FAILURE;}
 return BT::NodeStatus::RUNNING;
}
}

namespace pick_place_orchestrator {
HoldMeasuredArm::HoldMeasuredArm(const std::string &name,const BT::NodeConfig &cfg):BT::SyncActionNode(name,cfg),node_(cfg.blackboard->get<rclcpp::Node::SharedPtr>("node")){const auto group=getInput<std::string>("group").value();if(group!="robot_arm"&&group!="hand")throw std::runtime_error("Invalid measured hold group");group_=std::make_shared<moveit::planning_interface::MoveGroupInterface>(node_,group);}
BT::NodeStatus HoldMeasuredArm::tick(){
 updateBlackboardFeedback(config().blackboard,"PLACE_PHASE",getInput<std::string>("group").value()=="hand"?"HOLD_MEASURED_GRIP":"HOLD_SUPPORTED_ARM",10);
 std::shared_ptr<PlanningSceneReader> reader;
 (void)config().blackboard->get("scene_reader",reader);
 auto snapshot=readPlanningScene(node_,reader,"hold_measured_arm_scene",1023,1);
 if(!snapshot)return BT::NodeStatus::FAILURE;
 auto state=snapshot->robot_state;
 GetStateValidity::Request request;
 request.robot_state = state;
 auto validity = checkSceneStateValidity(node_, reader, request, "measured_hold_state_validity");
 if (!validity || !validity->valid) {
  reportFailure(config().blackboard, validity ? "Measured hold state is colliding" :
    "Measured hold validity response unavailable", 10);
  return BT::NodeStatus::FAILURE;
 }
 moveit::planning_interface::MoveGroupInterface::Plan plan;plan.start_state=state;auto &trajectory=plan.trajectory.joint_trajectory;trajectory.joint_names=group_->getActiveJoints();trajectory_msgs::msg::JointTrajectoryPoint point;
 for(const auto &name:trajectory.joint_names){auto it=std::find(state.joint_state.name.begin(),state.joint_state.name.end(),name);if(it==state.joint_state.name.end())return BT::NodeStatus::FAILURE;point.positions.push_back(state.joint_state.position[it-state.joint_state.name.begin()]);}
 point.velocities.assign(point.positions.size(),0.);point.accelerations.assign(point.positions.size(),0.);point.time_from_start=rclcpp::Duration::from_seconds(.001);trajectory.points.push_back(point);point.time_from_start=rclcpp::Duration::from_seconds(.5);trajectory.points.push_back(point);
 RCLCPP_INFO(node_->get_logger(),"Stage3 hold measured %s joints: replacing old pressure reference with a zero-motion checked trajectory",getInput<std::string>("group").value().c_str());
 return group_->execute(plan)==moveit::core::MoveItErrorCode::SUCCESS?BT::NodeStatus::SUCCESS:BT::NodeStatus::FAILURE;
}
}

namespace pick_place_orchestrator {
GripAlignment::GripAlignment(const std::string &name,const BT::NodeConfig &cfg):BT::StatefulActionNode(name,cfg),node_(cfg.blackboard->get<rclcpp::Node::SharedPtr>("node")) {
 sub_=node_->create_subscription<sensor_msgs::msg::JointState>("/joint_states",rclcpp::SensorDataQoS(),treeCallback<sensor_msgs::msg::JointState::SharedPtr>(this->config().blackboard,[this](sensor_msgs::msg::JointState::SharedPtr m){
  double l=NAN,r=NAN,v=0.;for(size_t i=0;i<m->name.size()&&i<m->position.size();++i){if(m->name[i]=="finger_left_joint")l=m->position[i];if(m->name[i]=="finger_right_joint")r=m->position[i];if((m->name[i]=="finger_left_joint"||m->name[i]=="finger_right_joint")&&i<m->velocity.size())v=std::max(v,std::abs(m->velocity[i]));}
  if(std::isfinite(l)&&std::isfinite(r)){std::lock_guard<std::mutex> lock(mutex_);left_=l;right_=r;speed_=v;stamp_=rclcpp::Time(m->header.stamp);}
 }));
}
BT::NodeStatus GripAlignment::onStart(){start_=node_->now();good_=rclcpp::Time(0,0,RCL_ROS_TIME);updateBlackboardFeedback(config().blackboard,getInput<std::string>("phase").value(),getInput<std::string>("step").value(),getInput<int>("step_index").value());return BT::NodeStatus::RUNNING;}
BT::NodeStatus GripAlignment::onRunning(){
 const auto now=node_->now();std::lock_guard<std::mutex> lock(mutex_);const double age=(now-stamp_).seconds();const double centre=(left_-right_)/2.,gap=.01+left_+right_;
 const bool valid=std::isfinite(centre)&&stamp_>=start_&&age>=0&&age<.25&&std::abs(centre)<getInput<double>("center_tolerance").value()&&gap>=(kitchenGraspWidth(kitchenPayload(node_))-.002)&&gap<=(kitchenGraspWidth(kitchenPayload(node_))+.001)&&speed_<.0005;
 if(valid){if(good_.nanoseconds()==0)good_=now;if((now-good_).seconds()>.5){RCLCPP_INFO(node_->get_logger(),"Stage3 grip aligned: centre %.6f gap %.6f speed %.6f",centre,gap,speed_);return BT::NodeStatus::SUCCESS;}}else good_=rclcpp::Time(0,0,RCL_ROS_TIME);
 if((now-start_).seconds()>getInput<double>("timeout").value()){RCLCPP_ERROR(node_->get_logger(),"Grip alignment rejected: centre %.6f gap %.6f speed %.6f age %.3f",centre,gap,speed_,age);reportFailure(config().blackboard,"Stage3 measured grasp not centered/stable",getInput<int>("step_index").value());return BT::NodeStatus::FAILURE;}
 return BT::NodeStatus::RUNNING;
}
}

namespace pick_place_orchestrator {
ToolOffset::ToolOffset(const std::string &name,const BT::NodeConfig &cfg):BT::SyncActionNode(name,cfg),node_(cfg.blackboard->get<rclcpp::Node::SharedPtr>("node")){group_=std::make_shared<moveit::planning_interface::MoveGroupInterface>(node_,"robot_arm");}
BT::NodeStatus ToolOffset::tick(){
 auto state=group_->getCurrentState(3.);if(!state)return BT::NodeStatus::FAILURE;const double back=getInput<double>("backoff").value(),up=getInput<double>("up").value();if(back<0||back>.3||up<0||up>.2)return BT::NodeStatus::FAILURE;
 auto t=state->getGlobalLinkTransform("ur5e_tool0");t.translation()-=back*t.linear().col(2);t.translation().z()+=up;Eigen::Quaterniond q(t.linear());geometry_msgs::msg::PoseStamped pose;pose.header.frame_id=group_->getPlanningFrame();pose.header.stamp=node_->now();pose.pose.position.x=t.translation().x();pose.pose.position.y=t.translation().y();pose.pose.position.z=t.translation().z();pose.pose.orientation.x=q.x();pose.pose.orientation.y=q.y();pose.pose.orientation.z=q.z();pose.pose.orientation.w=q.w();setOutput("pose",pose);return BT::NodeStatus::SUCCESS;
}
}
