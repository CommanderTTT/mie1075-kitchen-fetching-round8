#include "pick_place_orchestrator/evidence_paths.hpp"
#include "pick_place_orchestrator/native_quintic_check.hpp"
#include "pick_place_orchestrator/placement_preview.hpp"
#include <moveit/robot_state/conversions.hpp>
#include <moveit/move_group_interface/move_group_interface.hpp>

#include "pick_place_orchestrator/perception_acquire.hpp"
#include <behaviortree_cpp/bt_factory.h>
#include <std_srvs/srv/trigger.hpp>
#include <nlohmann/json.hpp>
#include <fstream>
#include <filesystem>
#include <thread>
#include <array>
#include <cmath>

int main(int argc,char **argv)
{
  rclcpp::init(argc, argv);
  auto options=rclcpp::NodeOptions().automatically_declare_parameters_from_overrides(true);
  auto node=std::make_shared<rclcpp::Node>("snapshot_grasp_probe",options);
  const char *env=std::getenv("GRASP_EVIDENCE");
  if(!env||!pick_place_orchestrator::isWorkspaceEvidencePath(env))return 65;
  const auto input=std::filesystem::path(env)/"replay_input.json";
  if(!node->has_parameter("continuous_mode"))node->declare_parameter("continuous_mode",true);
  const auto service_group=node->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
  auto service=node->create_service<std_srvs::srv::Trigger>("/r2_snapshot_grasp_probe",
    [node,input](const std::shared_ptr<std_srvs::srv::Trigger::Request>,
                 const std::shared_ptr<std_srvs::srv::Trigger::Response> result) {
      try {
        nlohmann::json data;
        std::ifstream stream(input);
        stream>>data;
        const auto & spec=data.at("parameters");
        for(auto it=spec.begin();it!=spec.end();++it) {
          const auto &v=it.value();
          rclcpp::Parameter p;
          if(v.is_boolean())p=rclcpp::Parameter(it.key(),v.get<bool>());
          else if(v.is_string())p=rclcpp::Parameter(it.key(),v.get<std::string>());
          else if(v.is_array())p=rclcpp::Parameter(it.key(),v.get<std::vector<double>>());
          else if(it.key()=="continuous_wrist_flip_sign")p=rclcpp::Parameter(it.key(),v.get<int>());
          else p=rclcpp::Parameter(it.key(),v.get<double>());
          if(!node->has_parameter(it.key()))node->declare_parameter(it.key(),p.get_parameter_value());
          else node->set_parameter(p);
        }
        if(data.value("task",std::string())=="empty_stow_replay"){
          using namespace pick_place_orchestrator;
          auto reader=std::make_shared<PlanningSceneReader>(node);
          auto snapshot=readPlanningScene(node,reader,"offline_empty_stow_scene_read",1023,2);
          if(!snapshot || !snapshot->robot_state.attached_collision_objects.empty())
            throw std::runtime_error("Expected an empty-arm authoritative scene clone");
          moveit::planning_interface::MoveGroupInterface group(node,"robot_arm");
          auto model=group.getRobotModel();
          if(!model)throw std::runtime_error("Missing installed robot model");
          moveit::core::RobotState start(model);
          moveit::core::robotStateMsgToRobotState(snapshot->robot_state,start);
          start.update();
          group.setStartState(start);
          group.setMaxVelocityScalingFactor(.20);
          group.setMaxAccelerationScalingFactor(.20);
          group.setPlanningTime(2.);
          group.setNumPlanningAttempts(1);
          if(!group.setNamedTarget("stowed"))throw std::runtime_error("Missing declared stow target");
          nlohmann::json evidence={{"scope","offline exact scene replay, no motion execution"},
                                   {"attempts",nlohmann::json::array()}};
          bool any=false;
          for(const std::string pipeline:{"pilz_industrial_motion_planner","ompl","ompl","ompl"}){
            auto begun=std::chrono::steady_clock::now();
            group.setPlanningPipelineId(pipeline);
            group.setPlannerId(pipeline=="ompl"?"":"PTP");
            group.setStartState(start);
            moveit::planning_interface::MoveGroupInterface::Plan plan;
            const auto code=group.plan(plan);
            bool planned=code==moveit::core::MoveItErrorCode::SUCCESS;
            bool checked=planned && checkNativeQuintic(node,model,plan.trajectory,reader,false,0.,0.,&*snapshot);
            evidence["attempts"].push_back({{"pipeline",pipeline},{"code",code.val},
              {"planner_returned_trajectory",planned},{"native_pass",checked},
              {"elapsed_s",std::chrono::duration<double>(std::chrono::steady_clock::now()-begun).count()}});
            any|=checked;
          }
          if(data.contains("previous_executed_approach")){
            const auto & previous=data.at("previous_executed_approach");
            moveit_msgs::msg::RobotTrajectory reversed;
            auto & trajectory=reversed.joint_trajectory;
            trajectory.joint_names=previous.at("joint_names").get<std::vector<std::string>>();
            const auto & points=previous.at("points");
            const auto total=points.back().at("t_ns").get<int64_t>();
            for(auto previous_point=points.rbegin();previous_point!=points.rend();++previous_point){
              trajectory_msgs::msg::JointTrajectoryPoint p;
              const auto time=total-previous_point->at("t_ns").get<int64_t>();
              p.time_from_start=rclcpp::Duration(std::chrono::nanoseconds(time));
              p.positions=previous_point->at("positions").get<std::vector<double>>();
              p.velocities=previous_point->at("velocities").get<std::vector<double>>();
              p.accelerations=previous_point->at("accelerations").get<std::vector<double>>();
              for(auto & velocity:p.velocities)velocity=-velocity;
              trajectory.points.push_back(std::move(p));
            }
            const auto aligned=[&](){
              if(trajectory.joint_names.size()!=6 || trajectory.points.size()<2 ||
                 trajectory.points.front().positions.size()!=6 || trajectory.points.front().velocities.size()!=6)
                return false;
              for(size_t j=0;j<6;++j){
                if(std::abs(trajectory.points.front().velocities[j])>.001 ||
                   std::abs(start.getVariablePosition(trajectory.joint_names[j])-
                            trajectory.points.front().positions[j])>.01)return false;
              }
              return true;
            }();
            const bool reverse_pass=aligned && checkNativeQuintic(node,model,reversed,reader,false,0.,0.,&*snapshot);
            evidence["reverse_pregrasp"]={{"start_state_compatible",aligned},{"native_pass",reverse_pass},
                                         {"previous_execution_source",previous.at("record")}};
            if(reverse_pass){
              auto previous_view=start;
              previous_view.setVariablePositions(trajectory.joint_names,trajectory.points.back().positions);
              previous_view.update();
              group.setStartState(previous_view);
              group.setPlanningPipelineId("ompl");
              group.setPlannerId("");
              moveit::planning_interface::MoveGroupInterface::Plan plan;
              const auto code=group.plan(plan);
              const bool planned=code==moveit::core::MoveItErrorCode::SUCCESS;
              const bool passed=planned && checkNativeQuintic(node,model,plan.trajectory,reader,false,0.,0.,&*snapshot);
              evidence["reverse_then_stow"]={{"planner_code",code.val},{"native_pass",passed}};
              any|=passed;
            }
          }
          const auto output=input.parent_path()/("empty_stow_"+std::to_string(
            std::chrono::steady_clock::now().time_since_epoch().count())+".json");
          std::ofstream(output)<<evidence.dump(2);
          result->success=any;
          result->message=any?"empty-stow replay native pass":"empty-stow replay native rejection";
          return;
        }
        if(data.value("task",std::string())=="counter_attachment_placement_recheck"){
          using namespace pick_place_orchestrator;
          const auto pos=data.at("destination_local_xyz").get<std::array<double,3>>();
          const auto yaw=data.at("destination_local_yaw").get<double>();
          const auto contact_width=data.at("contact_width_m").get<double>();
          if(!std::isfinite(yaw) || !std::isfinite(contact_width) || contact_width<=0. || contact_width>.1)
            throw std::runtime_error("Invalid offline prospective destination");
          const auto method=data.at("transfer_planner").get<std::string>();
          if(method!="WRIST_FLIP_SYNC")throw std::runtime_error("Only the recorded counter policy is supported");
          auto reader=std::make_shared<PlanningSceneReader>(node);
          const auto scene=readPlanningScene(node,reader,"offline_counter_attachment_read",1023,2);
          if(!scene)throw std::runtime_error("No fresh isolated counter-scene input");
          auto group=std::make_shared<moveit::planning_interface::MoveGroupInterface>(node,"robot_arm");
          geometry_msgs::msg::PoseStamped destination;
          destination.header.frame_id=group->getPlanningFrame();
          destination.pose.position.x=pos[0];
          destination.pose.position.y=pos[1];
          destination.pose.position.z=pos[2];
          destination.pose.orientation.z=std::sin(yaw/2.);
          destination.pose.orientation.w=std::cos(yaw/2.);
          bool complete=false;
          const bool passed=checkFuturePlacement(node,group,*scene,destination,method,contact_width,
              std::chrono::steady_clock::now()+std::chrono::seconds(12),complete);
          result->success=passed;
          result->message=passed?"placement plan passed":complete?"bounded placement search exhausted":"placement outcome censored";
          return;
        }
        const auto position=data.at("position").get<std::vector<double>>();
        const auto orientation=data.at("orientation").get<std::vector<double>>();
        if(position.size()!=3||orientation.size()!=4)throw std::runtime_error("Malformed replay pose");
        geometry_msgs::msg::PoseStamped pose;
        pose.header.frame_id=data.at("frame").get<std::string>();
        pose.header.stamp=node->now();
        pose.pose.position.x=position[0];pose.pose.position.y=position[1];pose.pose.position.z=position[2];
        pose.pose.orientation.x=orientation[0];pose.pose.orientation.y=orientation[1];
        pose.pose.orientation.z=orientation[2];pose.pose.orientation.w=orientation[3];
        BT::BehaviorTreeFactory factory;
        factory.registerNodeType<pick_place_orchestrator::PlanKitchenGrasp>("PlanKitchenGrasp");
        auto blackboard=BT::Blackboard::create();
        blackboard->set("node",node);
        blackboard->set("pose",pose);
        blackboard->set("offline_enumeration",data.value("offline_enumeration",false));
        const auto task=data.value("task",std::string("pickup"));
        const bool place=task=="placement";
        const bool base_preview=task=="base_preview";
        if(data.contains("declared_destination_map")){
          const auto x=data.at("declared_destination_map").get<std::array<double,4>>();
          geometry_msgs::msg::PoseStamped destination;
          destination.header.frame_id="map";
          destination.pose.position.x=x[0];destination.pose.position.y=x[1];destination.pose.position.z=x[2];
          destination.pose.orientation.z=std::sin(x[3]/2.);destination.pose.orientation.w=std::cos(x[3]/2.);
          blackboard->set("place_pose",destination);
        }
        if(base_preview){
          std::vector<geometry_msgs::msg::PoseStamped> preview;
          std::vector<int32_t> ids;
          for(const auto &item:data.at("preview_candidates")){
            const auto x=item.at("pose").get<std::array<double,3>>();
            geometry_msgs::msg::PoseStamped base;
            base.header.frame_id="map";base.header.stamp=node->now();
            base.pose.position.x=x[0];base.pose.position.y=x[1];
            base.pose.orientation.z=std::sin(x[2]/2.);base.pose.orientation.w=std::cos(x[2]/2.);
            preview.push_back(base);
            ids.push_back(item.at("candidate_id").get<int32_t>());
          }
          blackboard->set("preview_bases",preview);
          blackboard->set("preview_ids",ids);
        }
        if(place)factory.registerNodeType<pick_place_orchestrator::PlanPlace>("PlanPlace");
        auto tree=factory.createTreeFromText(
          base_preview ?
            R"(<root BTCPP_format="4"><BehaviorTree ID="Plan"><PlanKitchenGrasp target_pose="{pose}" check_base_only="true" preview_bases="{preview_bases}" preview_ids="{preview_ids}" chosen_base="{chosen_base}"/></BehaviorTree></root>)" :
          place ?
            R"(<root BTCPP_format="4"><BehaviorTree ID="Plan"><PlanPlace target_pose="{pose}" preserve_grip_center="true" clearance_retreat="true" retreat_height=".80" transfer_padding=".020"/></BehaviorTree></root>)" :
            R"(<root BTCPP_format="4"><BehaviorTree ID="Plan"><PlanKitchenGrasp target_pose="{pose}" pregrasp_joints="{pregrasp}" grasp_joints="{grasp}" lift_joints="{lift}" transport_joints="{transport}"/></BehaviorTree></root>)",
          blackboard);
        const auto status=tree.tickWhileRunning(std::chrono::milliseconds(25));
        result->success=status==BT::NodeStatus::SUCCESS;
        if(place)result->message=result->success?"placement plan passed":"placement plan rejected";
        else result->message=result->success?"connected plan passed":"connected plan rejected";
      } catch(const std::exception &error) {
        result->success=false;
        result->message=error.what();
      }
    },rclcpp::ServicesQoS(),service_group);
  rclcpp::executors::MultiThreadedExecutor executor(rclcpp::ExecutorOptions(),4);
  executor.add_node(node);
  executor.spin();
  rclcpp::shutdown();
}
