#include "pick_place_orchestrator/kitchen_payload.hpp"
#include "pick_place_orchestrator/perception_acquire.hpp"
#include <moveit/robot_state/conversions.hpp>
#include <moveit_msgs/msg/robot_trajectory.hpp>
#include <shape_msgs/msg/solid_primitive.hpp>
#include <cmath>
#include <moveit_msgs/srv/get_planning_scene.hpp>
#include <moveit_msgs/msg/planning_scene_components.hpp>
#include <algorithm>
namespace pick_place_orchestrator {
PlanGrasp::PlanGrasp(const std::string &name,const BT::NodeConfig &cfg):BT::StatefulActionNode(name,cfg),node_(cfg.blackboard->get<rclcpp::Node::SharedPtr>("node")) {
 group_=std::make_shared<moveit::planning_interface::MoveGroupInterface>(node_,"robot_arm");group_->startStateMonitor();
}
BT::PortsList PlanGrasp::providedPorts(){return {BT::InputPort<bool>("strict_touch_links",false,"Disallow payload contact with wrist collision links"),BT::InputPort<double>("grasp_height_offset",0.,"TCP height above perceived cylinder centre"),BT::InputPort<geometry_msgs::msg::PoseStamped>("target_pose"),BT::InputPort<std::string>("transport_planner","PTP","Checked transfer planner"),BT::InputPort<std::string>("lift_planner","PTP","Checked lift planner"),BT::InputPort<std::string>("transport_pose","stowed","Collision-checked named holding posture"),BT::InputPort<double>("grasp_depth",.03,"Physical TCP standoff and attached cylinder depth")};}
BT::NodeStatus PlanGrasp::onStart(){
 auto target=getInput<geometry_msgs::msg::PoseStamped>("target_pose").value();
 const auto transport_planner=getInput<std::string>("transport_planner").value();const auto lift_planner=getInput<std::string>("lift_planner").value();
 const bool strict_touch=getInput<bool>("strict_touch_links").value();
 const auto transport=getInput<std::string>("transport_pose").value();
 const double depth=getInput<double>("grasp_depth").value();if(!std::isfinite(depth)||depth<.02||depth>.055)return BT::NodeStatus::FAILURE;
 const double height=getInput<double>("grasp_height_offset").value();if(!std::isfinite(height)||height<0.||height>.15)return BT::NodeStatus::FAILURE;
 future_=std::async(std::launch::async,[this,target,depth,height,transport,transport_planner,lift_planner,strict_touch](){
  auto client=node_->create_client<moveit_msgs::srv::GetPlanningScene>("/get_planning_scene");
  if(!client->wait_for_service(std::chrono::seconds(3)))return false;
  auto req=std::make_shared<moveit_msgs::srv::GetPlanningScene::Request>();req->components.components=moveit_msgs::msg::PlanningSceneComponents::ALLOWED_COLLISION_MATRIX|moveit_msgs::msg::PlanningSceneComponents::WORLD_OBJECT_NAMES;
  auto response=client->async_send_request(req);if(response.wait_for(std::chrono::seconds(3))!=std::future_status::ready)return false;
  auto existing=response.get()->scene;bool floor=false;for(auto &o:existing.world.collision_objects)if(o.id=="kitchen_floor")floor=true;if(!floor)return false;
  auto matrix=existing.allowed_collision_matrix;
  auto index=[&matrix](const std::string &name){auto it=std::find(matrix.entry_names.begin(),matrix.entry_names.end(),name);if(it!=matrix.entry_names.end())return size_t(it-matrix.entry_names.begin());size_t n=matrix.entry_names.size();matrix.entry_names.push_back(name);for(auto &row:matrix.entry_values)row.enabled.push_back(false);moveit_msgs::msg::AllowedCollisionEntry row;row.enabled.resize(n+1,false);matrix.entry_values.push_back(row);return n;};
  auto f=index("kitchen_floor");for(auto link:{"left_wheel_link","right_wheel_link"}){auto i=index(link);matrix.entry_values[f].enabled[i]=true;matrix.entry_values[i].enabled[f]=true;}
  moveit_msgs::msg::PlanningScene diff;diff.is_diff=true;diff.robot_state.is_diff=true;diff.allowed_collision_matrix=matrix;moveit::planning_interface::PlanningSceneInterface psi;if(!psi.applyPlanningScene(diff))return false;
  if(kitchenPayload(node_).enabled){
   auto spec=kitchenPayload(node_);moveit_msgs::msg::CollisionObject target_object;target_object.id=payloadId(node_);target_object.header=target.header;target_object.operation=moveit_msgs::msg::CollisionObject::ADD;shape_msgs::msg::SolidPrimitive shape;shape.type=shape_msgs::msg::SolidPrimitive::CYLINDER;shape.dimensions={spec.height,spec.radius};target_object.primitives={shape};target_object.primitive_poses={target.pose};
   auto payload=index(payloadId(node_));for(auto link:{"finger_left","finger_right"}){auto finger=index(link);matrix.entry_values[payload].enabled[finger]=true;matrix.entry_values[finger].enabled[payload]=true;}
   moveit_msgs::msg::PlanningScene target_scene;target_scene.is_diff=true;target_scene.robot_state.is_diff=true;target_scene.allowed_collision_matrix=matrix;target_scene.world.collision_objects={target_object};if(!psi.applyPlanningScene(target_scene))return false;
   RCLCPP_INFO(node_->get_logger(),"Kitchen preflight includes observed target and other observed objects; only intentional finger-target contact allowed until attach");
  }
  RCLCPP_INFO(node_->get_logger(),"Stage3 permits only necessary left/right wheel contacts with kitchen_floor; existing ACM preserved");
  auto state=group_->getCurrentState(3.);if(!state)return false;
  auto publisher=node_->create_publisher<moveit_msgs::msg::RobotTrajectory>("/stage3/preflight_trajectory",10);
  // Open fingers in the virtual start only: this node never executes a plan.
  state->setVariablePosition("finger_left_joint",.04);state->setVariablePosition("finger_right_joint",.04);
  const auto *jmg=state->getJointModelGroup("robot_arm");
  group_->setPlanningPipelineId("pilz_industrial_motion_planner");group_->setPlannerId("PTP");group_->setPlanningTime(3.);group_->setMaxVelocityScalingFactor(.10);group_->setMaxAccelerationScalingFactor(.10);
  group_->clearPathConstraints();
  geometry_msgs::msg::PoseStamped base;config().blackboard->get("optimized_pick_base_pose",base);
  const double yaw=std::atan2(target.pose.position.y-base.pose.position.y,target.pose.position.x-base.pose.position.x);
  moveit_msgs::msg::AttachedCollisionObject attached;attached.link_name="ur5e_tool0";attached.object.header.frame_id="ur5e_tool0";attached.object.id=payloadId(node_);attached.object.operation=moveit_msgs::msg::CollisionObject::ADD;
  shape_msgs::msg::SolidPrimitive shape;shape.type=shape_msgs::msg::SolidPrimitive::CYLINDER;auto spec=kitchenPayload(node_);shape.dimensions={spec.height,spec.radius};attached.object.primitives={shape};geometry_msgs::msg::Pose payload;payload.position.x=height;payload.position.z=depth;payload.orientation.y=.70710678;payload.orientation.w=.70710678;attached.object.primitive_poses={payload};attached.touch_links={"finger_left","finger_right","ur5e_tool0","ur5e_flange"};if(!strict_touch)attached.touch_links.push_back("ur5e_wrist_3_link");
  for(int step=0;step<5;++step){
   moveit_msgs::msg::RobotState start;moveit::core::robotStateToRobotStateMsg(*state,start);
   if(step>=3)start.attached_collision_objects.push_back(attached);
   group_->setStartState(start);
   if(step==0)group_->setNamedTarget("grasp_ready");
   else if(step==4)group_->setNamedTarget(transport);
   else{
    auto pose=target;pose.pose.position.z+=height;double offset=step==1?.20:depth;pose.pose.position.x-=offset*std::cos(yaw);pose.pose.position.y-=offset*std::sin(yaw);if(step==3)pose.pose.position.z+=.15;
    pose.pose.orientation.x=-.70710678*std::sin(yaw/2);pose.pose.orientation.y=.70710678*std::cos(yaw/2);pose.pose.orientation.z=.70710678*std::sin(yaw/2);pose.pose.orientation.w=.70710678*std::cos(yaw/2);
    group_->setPoseReferenceFrame(pose.header.frame_id);group_->setPoseTarget(pose,"ur5e_tool0");
   }
   group_->setPlannerId(step==2?"LIN":(step==3?lift_planner:(step==4?transport_planner:"PTP")));
   moveit::planning_interface::MoveGroupInterface::Plan plan;auto result=group_->plan(plan);
   RCLCPP_INFO(node_->get_logger(),"Stage3 preflight segment %d code %d points %zu",step,result.val,plan.trajectory.joint_trajectory.points.size());
   if(result!=moveit::core::MoveItErrorCode::SUCCESS||plan.trajectory.joint_trajectory.points.empty())return false;
   publisher->publish(plan.trajectory);auto &trajectory=plan.trajectory.joint_trajectory;state->setVariablePositions(trajectory.joint_names,trajectory.points.back().positions);state->update();
   if(!state->satisfiesBounds(jmg))return false;
  }
  group_->setStartStateToCurrentState();return true;
 });return BT::NodeStatus::RUNNING;
}
BT::NodeStatus PlanGrasp::onRunning(){if(future_.wait_for(std::chrono::seconds(0))!=std::future_status::ready)return BT::NodeStatus::RUNNING;try{if(future_.get())return BT::NodeStatus::SUCCESS;}catch(const std::exception &e){RCLCPP_ERROR(node_->get_logger(),"Stage3 preflight exception %s",e.what());}reportFailure(config().blackboard,"Stage3 IK/collision/trajectory preflight failed",4);return BT::NodeStatus::FAILURE;}
void PlanGrasp::onHalted(){if(future_.valid())future_.wait();}
}
