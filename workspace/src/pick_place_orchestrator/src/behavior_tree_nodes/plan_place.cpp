#include "pick_place_orchestrator/evidence_paths.hpp"
#include "pick_place_orchestrator/placement_preview.hpp"
#include <moveit/planning_pipeline/planning_pipeline.hpp>
#include "pick_place_orchestrator/native_quintic_check.hpp"
#include "pick_place_orchestrator/kitchen_payload.hpp"
#include "pick_place_orchestrator/perception_acquire.hpp"
#include <moveit/planning_scene/planning_scene.hpp>
#include <moveit/robot_state/conversions.hpp>
#include <moveit_msgs/srv/get_planning_scene.hpp>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <random>
#include <moveit/robot_trajectory/robot_trajectory.hpp>
#include <moveit/trajectory_processing/time_optimal_trajectory_generation.hpp>
#include <sstream>
#include <iomanip>
#include <cmath>
#include <array>
#include <limits>
#include <cstdlib>
#include <string_view>
#include <nlohmann/json.hpp>
#include <fstream>
#include <filesystem>
namespace pick_place_orchestrator {
namespace {
struct PlacementInput {
  geometry_msgs::msg::PoseStamped target,release_reference;
  std::string transfer_planner;
  double transfer_padding=0.,grasp_height=0.,retreat_height=0.;
  bool verify_current=false,clearance=false,preserve_center=false;
  bool release_current=false,supported_release=false,has_reference=false;
};

struct PlacementSolution {
  std::string joints_;
  moveit_msgs::msg::RobotTrajectory transfer_;
  std::vector<double> checked_opening_;
  double offset_=0.;
  geometry_msgs::msg::PoseStamped release_,clearance_,withdraw_;
};

bool evaluatePlacement(
  const rclcpp::Node::SharedPtr &node_,
  const std::shared_ptr<moveit::planning_interface::MoveGroupInterface> &group_,
  tf2_ros::Buffer *buffer,
  const std::shared_ptr<PlanningSceneReader> &native_scene_reader,
  PlacementInput input,PlacementSolution &solution,
  const moveit_msgs::msg::PlanningScene *isolated_scene=nullptr,
  double contact_width_override=0.,
  std::chrono::steady_clock::time_point deadline={}, bool *search_exhausted=nullptr)
{
  auto &[target,release_reference,transfer_planner,transfer_padding,grasp_height,retreat_height,
    verify_current,clearance,preserve_center,release_current,supported_release,has_reference]=input;
  const auto planning_start=std::chrono::steady_clock::now();
  auto snapshot = isolated_scene ? std::optional<moveit_msgs::msg::PlanningScene>(*isolated_scene) :
    readPlanningScene(node_, native_scene_reader, "plan_place_scene_read", 1023, 1);
  if (!snapshot) return false;
  auto message = std::move(*snapshot);auto model=group_->getRobotModel();auto original=std::make_shared<planning_scene::PlanningScene>(model);original->setPlanningSceneMsg(message);
  auto start=original->getCurrentState();if(!start.hasAttachedBody(payloadId(node_)))return false;
  const auto *jmg=model->getJointModelGroup("robot_arm");
  const bool short_side=kitchenPayload(node_).enabled&&node_->get_parameter("kitchen_grasp_style").as_string()=="side";double side_hover=0.;Eigen::Isometry3d short_relative=Eigen::Isometry3d::Identity();
  if(short_side){
    double rim=-1.;const auto support=node_->get_parameter_or<std::string>("continuous_support_id","");
    if(!support.empty()&&support!="place_table__base_col"){
      const auto object=original->getWorld()->getObject(support);if(!object||object->shapes_.size()!=1||object->shapes_.front()->type!=shapes::BOX)return false;
      const auto *box=static_cast<const shapes::Box*>(object->shapes_.front().get());const auto &t=object->global_shape_poses_.front();rim=t.translation().z()+(t.linear().cwiseAbs()*Eigen::Vector3d(box->size[0]/2.,box->size[1]/2.,box->size[2]/2.)).z();
    }else for(const auto *id:{"place_table__north_wall_col","place_table__south_wall_col","place_table__east_wall_col","place_table__west_wall_col"}){
      const auto wall=original->getWorld()->getObject(id);if(!wall||wall->shapes_.size()!=1||wall->shapes_.front()->type!=shapes::BOX)return false;
      const auto *box=static_cast<const shapes::Box*>(wall->shapes_.front().get());const auto &t=wall->global_shape_poses_.front();Eigen::Vector3d half(box->size[0]/2.,box->size[1]/2.,box->size[2]/2.);rim=std::max(rim,t.translation().z()+(t.linear().cwiseAbs()*half).z());
    }
    const auto *body=start.getAttachedBody(payloadId(node_));bool origin=false;const auto &frame=body->getSubframeTransform((payloadId(node_)+"/class_origin"),&origin);if(origin)short_relative=body->getPose()*frame;else{if(body->getShapePosesInLinkFrame().size()!=1)return false;short_relative=body->getShapePosesInLinkFrame().front();}const auto &tool=start.getGlobalLinkTransform("ur5e_tool0");const double object_dz=(tool.linear()*short_relative.translation()).z();side_hover=rim+(support.empty()||support=="place_table__base_col"?.020:node_->get_parameter_or<double>("continuous_preplacement_clearance",.02))+kitchenPayload(node_).height/2.-object_dz;
    RCLCPP_INFO(node_->get_logger(),"Short entry TCP %.6f from actual support/rim %.6f, class height and grasp transform; nominal object bottom clearance %.1fmm (release gap remains5mm)",side_hover,rim,1000.*(support.empty()||support=="place_table__base_col"?.020:node_->get_parameter_or<double>("continuous_preplacement_clearance",.02)));
  }
  auto transform_json=[](const Eigen::Isometry3d &pose){
    const Eigen::Quaterniond q(pose.linear());
    return nlohmann::json{{"xyz_m",{pose.translation().x(),pose.translation().y(),pose.translation().z()}},
                          {"xyzw",{q.x(),q.y(),q.z(),q.w()}}};
  };
  if(release_current){
   if(!verify_current)return false;
   const auto &t=start.getGlobalLinkTransform("ur5e_tool0");Eigen::Quaterniond q(t.linear());
   if(!supported_release){
    if(!has_reference||release_reference.header.frame_id!=group_->getPlanningFrame())return false;
    const auto &p=release_reference.pose.position;Eigen::Vector3d expected(p.x,p.y,p.z);const auto &r=release_reference.pose.orientation;Eigen::Quaterniond orientation(r.w,r.x,r.y,r.z);
    if((t.translation()-expected).norm()>.003||q.angularDistance(orientation.normalized())>.02){RCLCPP_WARN(node_->get_logger(),"Unsupported release has not reached its checked free-space reference");return false;}
   }
   RCLCPP_INFO(node_->get_logger(),"Stage3 release mode: %s",supported_release?"PHYSICAL_FLOOR_CONTACT":"CHECKED_RELEASE_CLEARANCE");target.header.frame_id=group_->getPlanningFrame();target.pose.position.x=t.translation().x();target.pose.position.y=t.translation().y();target.pose.position.z=t.translation().z();target.pose.orientation.x=q.x();target.pose.orientation.y=q.y();target.pose.orientation.z=q.z();target.pose.orientation.w=q.w();
  }else{
  target.header.stamp=rclcpp::Time(0);target.pose.position.z+=.005+(short_side?0.:grasp_height);
  if(target.header.frame_id!=group_->getPlanningFrame()){
    if(!buffer)return false;
    try{target=buffer->transform(target,group_->getPlanningFrame(),tf2::durationFromSec(1.));}
    catch(const std::exception &){return false;}
  }
  if(short_side){

    Eigen::Isometry3d object=Eigen::Isometry3d::Identity();const auto &p=target.pose.position;const auto &q=target.pose.orientation;object.translation()=Eigen::Vector3d(p.x,p.y,p.z);object.linear()=Eigen::Quaterniond(q.w,q.x,q.y,q.z).normalized().toRotationMatrix();
    Eigen::Isometry3d tool=object*short_relative.inverse();
    // A salt cylinder's yaw is unobserved and its entire registered profile
    // is axially symmetric. Choose the equivalent upright yaw that matches
    // the inherited supported wrist-flip orientation. Keep center, cap axis,
    // the attachment transform, and every release/trajectory check.
    const char *allow_salt_yaw=std::getenv("MIE1075_R5_SALT_PLACE_SYMMETRY");
    if(allow_salt_yaw && std::string_view(allow_salt_yaw)=="1" &&
       kitchenPayload(node_).target_class=="salt_jar" &&
       kitchenPayload(node_).shape=="cylinder" && transfer_planner=="WRIST_FLIP_SYNC"){
      const auto sign=node_->get_parameter_or<int>("continuous_wrist_flip_sign",1);
      if(sign!=1 && sign!=-1)return false;
      auto canonical=start;
      std::vector<double> q;
      canonical.copyJointGroupPositions(jmg,q);
      q[0]=-M_PI/2.;
      q[3]-=sign*M_PI;
      q[4]=0.;
      q[5]+=sign*M_PI;
      canonical.setJointGroupPositions(jmg,q);
      canonical.update();
      const auto preferred=canonical.getGlobalLinkTransform("ur5e_tool0");
      const Eigen::Vector3d preferred_axis=preferred.linear().col(2);
      const Eigen::Vector3d desired_axis=tool.linear().col(2);
      if(preferred_axis.head<2>().norm()>.98 && desired_axis.head<2>().norm()>.98){
        const double change=std::remainder(
          std::atan2(preferred_axis.y(),preferred_axis.x())-
          std::atan2(desired_axis.y(),desired_axis.x()),2.*M_PI);
        if(std::abs(change)>.015 && std::abs(change)<=.45){
          auto equivalent=object;
          equivalent.linear()=Eigen::AngleAxisd(change,Eigen::Vector3d::UnitZ())*object.linear();
          auto trial=equivalent*short_relative.inverse();
          if(Eigen::Quaterniond(trial.linear()).angularDistance(Eigen::Quaterniond(preferred.linear()))<=.02){
            object=equivalent;
            tool=trial;
            RCLCPP_INFO(node_->get_logger(),"R5_SALT_PLACE_SYMMETRY yaw_delta_rad=%.9f unchanged_object_center=1 full_release_checks=1",change);
          }
        }
      }
    }
    if(kitchenPayload(node_).shape=="box"){
      // Upright rectangular package has documented yaw symmetry pi. Choose
      // the equivalent far-side TCP approach, then run ALL collision checks.
      // This avoids a frame-canonicalization flip selecting the near rim.
      auto equivalent=object;equivalent.linear()=object.linear()*Eigen::AngleAxisd(M_PI,Eigen::Vector3d::UnitZ()).toRotationMatrix();const Eigen::Isometry3d candidate=equivalent*short_relative.inverse();
      if(candidate.translation().x()>tool.translation().x()){object=equivalent;tool=candidate;RCLCPP_INFO(node_->get_logger(),"Cuboid release: equivalent pi-yaw representative selected for far-side TCP; full collision checks follow");}
    }
    Eigen::Quaterniond rotation(tool.linear());target.pose.position.x=tool.translation().x();target.pose.position.y=tool.translation().y();target.pose.position.z=tool.translation().z();target.pose.orientation.x=rotation.x();target.pose.orientation.y=rotation.y();target.pose.orientation.z=rotation.z();target.pose.orientation.w=rotation.w();
    RCLCPP_INFO(node_->get_logger(),"Short side release TCP from desired object pose times inverse recorded grasp transform: xyz %.6f %.6f %.6f q %.6f %.6f %.6f %.6f",target.pose.position.x,target.pose.position.y,target.pose.position.z,target.pose.orientation.x,target.pose.orientation.y,target.pose.orientation.z,target.pose.orientation.w);
  }else target.pose.orientation=group_->getCurrentPose("ur5e_tool0").pose.orientation;
  }
  Eigen::Isometry3d tcp=Eigen::Isometry3d::Identity();const auto &p=target.pose.position;const auto &o=target.pose.orientation;tcp.translation()=Eigen::Vector3d(p.x,p.y,p.z);tcp.linear()=Eigen::Quaterniond(o.w,o.x,o.y,o.z).normalized().toRotationMatrix();
  auto nearest_winding=[&](moveit::core::RobotState &state,const std::vector<double> &reference){std::vector<double> q;state.copyJointGroupPositions(jmg,q);const auto &names=jmg->getVariableNames();for(size_t k=0;k<q.size();++k){const auto &bounds=model->getVariableBounds(names[k]);double best=q[k];for(int turn=-2;turn<=2;++turn){double value=q[k]+2*M_PI*turn;if(value>=bounds.min_position_&&value<=bounds.max_position_&&std::abs(value-reference[k])<std::abs(best-reference[k]))best=value;}q[k]=best;}state.setJointGroupPositions(jmg,q);state.update();};
  std::filesystem::path audit_path;
  if(kitchenPayload(node_).enabled){
    if(const char *folder=std::getenv("GRASP_EVIDENCE")){
      const std::filesystem::path root(folder);
      if(isWorkspaceEvidencePath(root)){
        audit_path=root/("kitchen_place_request_"+std::to_string(
          std::chrono::steady_clock::now().time_since_epoch().count()));
        std::vector<double> current;
        start.copyJointGroupPositions(jmg,current);
        const nlohmann::json request={
          {"scene_frame",group_->getPlanningFrame()},
          {"isolated_future_preview",isolated_scene!=nullptr},
          {"payload_id",payloadId(node_)},{"attached_link","ur5e_tool0"},
          {"tool_T_object",transform_json(short_relative)},
          {"relative_transform_valid",short_side},
          {"requested_release_tool",transform_json(tcp)},
          {"current_joints_rad",current},{"joint_names",jmg->getVariableNames()},
          {"transfer_planner",transfer_planner},{"verify_from_current",verify_current},
          {"release_from_current",release_current},{"supported_release",supported_release},
          {"requested_retreat_tcp_height_m",retreat_height}};
        std::ofstream(audit_path.string()+".json")<<request.dump(2);
        std::ofstream(audit_path.string()+"_scene.yaml")<<rosidl_generator_traits::to_yaml(message);
      }
    }
  }
  std::ofstream candidate_log;
  if(!audit_path.empty())candidate_log.open(audit_path.string()+"_candidates.jsonl");
  size_t candidate_event=0;
  auto record_candidate=[&](int seed,double hover,const char *stage,
                            const moveit::core::RobotState &state,
                            const planning_scene::PlanningScene *collision_scene=nullptr){
    if(!candidate_log.is_open())return;
    std::vector<double> joints;
    state.copyJointGroupPositions(jmg,joints);
    nlohmann::json entry={{"seed",seed},{"hover_m",std::isfinite(hover) ?
      nlohmann::json(hover) : nlohmann::json(nullptr)},{"stage",stage},{"joints_rad",joints},
      {"request",audit_path.filename().string()}};
    const std::string request_id=audit_path.filename().string();
    entry["candidate_id"]=request_id+"/seed_"+std::to_string(seed)+
      (std::isfinite(hover)?"/hover_um_"+std::to_string(std::llround(hover*1e6)):"/release_seed");
    entry["candidate_event"]=candidate_event++;
    entry["elapsed_wall_s"]=std::chrono::duration<double>(
      std::chrono::steady_clock::now()-planning_start).count();
    if(collision_scene){
      collision_detection::CollisionRequest query;
      collision_detection::CollisionResult result;
      query.contacts=true;
      query.max_contacts=8;
      query.max_contacts_per_pair=1;
      collision_scene->checkCollision(query,result,state);
      entry["scene_contact_pairs"]=nlohmann::json::array();
      for(const auto &[pair,contacts]:result.contacts){
        for(const auto &contact:contacts)entry["scene_contact_pairs"].push_back(
          {{"body1",pair.first},{"body2",pair.second},{"depth_m",contact.depth}});
      }
      entry["finger_positions_m"]={state.getVariablePosition("finger_left_joint"),
                                    state.getVariablePosition("finger_right_joint")};
    }
    candidate_log<<entry.dump() << '\n';
  };
  const int flip_sign=node_->get_parameter_or<int>("continuous_wrist_flip_sign",1);if(flip_sign!=1&&flip_sign!=-1)return false;
  std::array<int,9> rejected{};
  std::mt19937 generator(1075);std::uniform_real_distribution<double> random(-2.8,2.8);
  if(verify_current&&(start.getGlobalLinkTransform("ur5e_tool0").translation().head<2>()-tcp.translation().head<2>()).norm()>.012)return false;
  const double no_hover=std::numeric_limits<double>::quiet_NaN();
  std::unique_ptr<planning_pipeline::PlanningPipeline> local_pilz,local_ompl;
  auto expired=[&](){return isolated_scene && std::chrono::steady_clock::now()>=deadline;};
  auto plan_transfer=[&](moveit::planning_interface::MoveGroupInterface::Plan &plan,bool ompl){
    if(!isolated_scene)return group_->plan(plan)==moveit::core::MoveItErrorCode::SUCCESS;
    if(expired())return false;
    auto &pipeline=ompl?local_ompl:local_pilz;
    if(!pipeline)pipeline=std::make_unique<planning_pipeline::PlanningPipeline>(model,node_,
        ompl?"ompl":"pilz_industrial_motion_planner");
    moveit_msgs::msg::MotionPlanRequest request;
    group_->constructMotionPlanRequest(request);
    moveit::core::robotStateToRobotStateMsg(start,request.start_state);
    request.allowed_planning_time=std::min(1.5,std::chrono::duration<double>(
      deadline-std::chrono::steady_clock::now()).count());
    if(request.allowed_planning_time<.05)return false;
    request.num_planning_attempts=1;
    planning_interface::MotionPlanResponse response;
    if(!pipeline->generatePlan(original,request,response) || !response.trajectory ||
       response.error_code!=moveit::core::MoveItErrorCode::SUCCESS)return false;
    response.trajectory->getRobotTrajectoryMsg(plan.trajectory);
    return !expired();
  };
  for(int seed=0;seed<(verify_current?1:32)&&!expired();++seed){
   auto scene=std::make_shared<planning_scene::PlanningScene>(model);scene->setPlanningSceneMsg(message);auto release=start;
   if(seed==0&&kitchenPayload(node_).enabled){const auto fixed=node_->get_parameter("kitchen_release_seed").as_double_array();if(fixed.size()==6)release.setJointGroupPositions(jmg,fixed);}
   if(seed>0){std::vector<double> q(6);for(auto &v:q)v=random(generator);q[1]=-std::abs(q[1])-.2;release.setJointGroupPositions(jmg,q);}
   bool invalid_reported=false;
   auto valid=[&](moveit::core::RobotState *s,const moveit::core::JointModelGroup *g,const double *q){s->setJointGroupPositions(g,q);s->update();const bool bounds=s->satisfiesBounds(),collision=scene->isStateColliding(*s,"",false);if((!bounds||collision)&&!invalid_reported&&kitchenPayload(node_).enabled){invalid_reported=true;RCLCPP_INFO(node_->get_logger(),"Short release candidate invalid: bounds=%d collision=%d",int(bounds),int(collision));collision_detection::CollisionRequest request;request.contacts=true;request.max_contacts=8;collision_detection::CollisionResult result;scene->checkCollision(request,result,*s);for(const auto &pair:result.contacts)RCLCPP_INFO(node_->get_logger(),"Short release rejected pair %s / %s depth %.6f",pair.first.first.c_str(),pair.first.second.c_str(),pair.second.empty()?0.:pair.second.front().depth);}return bounds&&!collision;};
    auto walk=[&](moveit::core::RobotState &s,const Eigen::Isometry3d &goal){
      auto from=s.getGlobalLinkTransform("ur5e_tool0");int count=std::max(1,int(std::ceil((goal.translation()-from.translation()).norm()/.005)));
      for(int i=1;i<=count;++i){if(expired())return false;Eigen::Isometry3d point=goal;point.translation()=from.translation()+(goal.translation()-from.translation())*(double(i)/count);std::vector<double> before,after;s.copyJointGroupPositions(jmg,before);if(!s.setFromIK(jmg,point,"ur5e_tool0",.05,valid))return false;if(transfer_planner=="WRIST_FLIP_SYNC")nearest_winding(s,before);s.copyJointGroupPositions(jmg,after);for(size_t k=0;k<before.size();++k)if(std::abs(after[k]-before[k])>.20)return false;}return true;};
   if(verify_current){release=start;if(!walk(release,tcp)){++rejected[0];record_candidate(seed,no_hover,"release_ik",release);continue;}}else if(!release.setFromIK(jmg,tcp,"ur5e_tool0",.10,valid)){++rejected[0];record_candidate(seed,no_hover,"release_ik",release);continue;}
   if(!verify_current&&transfer_planner=="WRIST_FLIP_SYNC") {
    std::vector<double> q,initial;release.copyJointGroupPositions(jmg,q);start.copyJointGroupPositions(jmg,initial);auto reference=q;reference[0]=initial[0];nearest_winding(release,reference);release.copyJointGroupPositions(jmg,q);reference=q;reference[3]=initial[1]+initial[2]+initial[3]-flip_sign*M_PI-q[1]-q[2];reference[4]=-q[0]-M_PI/2;reference[5]=initial[5]+flip_sign*M_PI;nearest_winding(release,reference);release.copyJointGroupPositions(jmg,q);
    if(std::abs(q[3]-reference[3])>.02||std::abs(q[4]-reference[4])>.02||std::abs(q[5]-reference[5])>.02||!release.satisfiesBounds()||scene->isStateColliding(release,"",false)){++rejected[0];record_candidate(seed,no_hover,"release_ik",release);continue;}
   }
   for(double height:(verify_current?std::vector<double>{start.getGlobalLinkTransform("ur5e_tool0").translation().z()}:(short_side?std::vector<double>{side_hover,side_hover+.005,side_hover+.010}:std::vector<double>{.85,.875,.90,.925}))){
    if(expired())return false;
    scene->setPlanningSceneMsg(message);

    auto high=release;Eigen::Isometry3d above=tcp;above.translation().z()=height;if(verify_current){high=start;above=start.getGlobalLinkTransform("ur5e_tool0");}else if(!walk(high,above)){++rejected[1];record_candidate(seed,height,"hover",high);continue;}
    auto descent=high;if(!walk(descent,tcp)){++rejected[2];record_candidate(seed,height,"descent",descent);continue;}
    auto opened=descent;
    const double left=descent.getVariablePosition("finger_left_joint");
    const double right=descent.getVariablePosition("finger_right_joint");
    const auto payload=kitchenPayload(node_);
    const double minimum_aperture=payload.enabled?(contact_width_override>0.?contact_width_override:kitchenGraspWidth(payload))+.015:.075;
    const double max_increment=std::min(.06-left,.06-right);
    std::vector<double> increments{max_increment};
    const char *narrow_option=std::getenv("MIE1075_R4_TEA_OPENING");
    const bool reduced_allowed=narrow_option && std::string_view(narrow_option)=="1" &&
      preserve_center && payload.target_class=="tea_box" &&
      node_->get_parameter_or<std::string>("continuous_support_id","")=="place_table__base_col";
    if(reduced_allowed){
      // Keep the original opening first. This second aperture exceeds both
      // the legacy controller gate and the evaluator's contact-width margin.
      const double aperture=std::max(.082,minimum_aperture+.007);
      const double increment=(aperture-.01-left-right)/2.;
      if(increment>0. && increment<max_increment)increments.push_back(increment);
    }
    bool opening_valid=false;
    double left_open=0., right_open=0.;
    for(double increment:increments){
      left_open=preserve_center?left+increment:.06;
      right_open=preserve_center?right+increment:.06;
      if(.01+left_open+right_open<minimum_aperture)continue;
      opened=descent;
      opening_valid=true;
      for(int i=1;i<=12;++i){
        const double alpha=double(i)/12;
        opened.setVariablePosition("finger_left_joint",(1-alpha)*left+alpha*left_open);
        opened.setVariablePosition("finger_right_joint",(1-alpha)*right+alpha*right_open);
        opened.update();
        if(!opened.satisfiesBounds()||scene->isStateColliding(opened,"",false)){
          opening_valid=false;
          record_candidate(seed,height,increment==max_increment?"full_opening_collision":"reduced_opening_collision",opened,scene.get());
          break;
        }
      }
      if(opening_valid)break;
    }
    if(!opening_valid){++rejected[3];record_candidate(seed,height,"opening_exhausted",opened);continue;}
    scene->setCurrentState(opened);moveit_msgs::msg::AttachedCollisionObject detach;detach.link_name="ur5e_tool0";detach.object.id=payloadId(node_);detach.object.operation=moveit_msgs::msg::CollisionObject::REMOVE;
    if(!scene->processAttachedCollisionObjectMsg(detach)){++rejected[4];record_candidate(seed,height,"detach",opened);continue;}
    opened.clearAttachedBody(payloadId(node_));opened.update();if(scene->isStateColliding(opened,"",false)){if(rejected[5]==0){collision_detection::CollisionRequest cq;cq.contacts=true;cq.max_contacts=10;collision_detection::CollisionResult cr;scene->checkCollision(cq,cr,opened);for(const auto &pair:cr.contacts)RCLCPP_WARN(node_->get_logger(),"Stage3 released-state collision %s / %s depth %.6f",pair.first.first.c_str(),pair.first.second.c_str(),pair.second.empty()?0.:pair.second.front().depth);}++rejected[5];record_candidate(seed,height,"released_collision",opened);continue;}
    auto retreat=opened;Eigen::Isometry3d clear=tcp,withdraw=above;withdraw.translation().z()=std::max(withdraw.translation().z(),retreat_height);
    if(clearance){
     if(short_side){clear=tcp;clear.translation().z()=side_hover;withdraw=clear;withdraw.translation()+=(node_->get_parameter_or<std::string>("continuous_support_id","").empty()||node_->get_parameter_or<std::string>("continuous_support_id","")=="place_table__base_col"?.18:-node_->get_parameter_or<double>("continuous_counter_withdrawal",.18))*tcp.linear().col(2);withdraw.translation().z()=std::max(side_hover,retreat_height);}
     else{clear.translation()-=.02*tcp.linear().col(2);clear.translation().z()+=.02;withdraw.translation().head<2>()=clear.translation().head<2>();}
     if(!walk(retreat,clear)){++rejected[6];record_candidate(seed,height,"retreat",retreat);continue;}
    }
    if(!walk(retreat,withdraw)){++rejected[6];record_candidate(seed,height,"retreat",retreat);continue;}
    auto stow=retreat;stow.setToDefaultValues(jmg,"stowed");std::vector<double> from,to;retreat.copyJointGroupPositions(jmg,from);stow.copyJointGroupPositions(jmg,to);bool stow_valid=true;
    for(int i=0;i<=160;++i){std::vector<double> q(6);for(size_t k=0;k<q.size();++k)q[k]=from[k]+(to[k]-from[k])*double(i)/160;auto s=retreat;s.setJointGroupPositions(jmg,q);s.update();if(!s.satisfiesBounds()||scene->isStateColliding(s,"",false)){stow_valid=false;break;}}
    if(!stow_valid){++rejected[7];record_candidate(seed,height,"stow",stow);continue;}
    std::vector<double> positions;high.copyJointGroupPositions(jmg,positions);group_->setStartStateToCurrentState();group_->setJointValueTarget(positions);group_->setPlanningPipelineId("pilz_industrial_motion_planner");group_->setPlannerId(transfer_planner);const bool counter=node_->get_parameter_or<bool>("continuous_mode",false)&&node_->get_parameter_or<std::string>("continuous_support_id","")!="place_table__base_col";group_->setMaxVelocityScalingFactor(counter?.05:.15);group_->setMaxAccelerationScalingFactor(counter?.05:.10);group_->setPlanningTime(3.);moveit::planning_interface::MoveGroupInterface::Plan transfer;
    if(!verify_current&&transfer_planner=="WRIST_FLIP_SYNC") {
     if(!counter){++rejected[8];record_candidate(seed,height,"transfer",high);continue;}auto check_scene=std::make_shared<planning_scene::PlanningScene>(model);check_scene->setPlanningSceneMsg(message);std::vector<double> initial;start.copyJointGroupPositions(jmg,initial);const double sum=initial[1]+initial[2]+initial[3];bool found=false;
     std::vector<std::pair<double,double>> candidates={{initial[1],initial[2]},{-1.4,-1.1},{-1.6,-.9},{-1.8,-.6},{-1.2,-.8},{-1.4,-.5},{-1.6,-.3},{-1.0,-1.4}};
     for(const auto &candidate:candidates){if(expired())return false;auto a=initial;a[0]=-M_PI/2;a[1]=candidate.first;a[2]=candidate.second;a[3]=sum-a[1]-a[2];a[4]=0.;auto b=a;b[3]-=flip_sign*M_PI;b[5]+=flip_sign*M_PI;std::vector<std::vector<double>> waypoints={initial,a,b,positions};robot_trajectory::RobotTrajectory path(model,"robot_arm");bool safe=true;
      for(size_t segment=1;segment<waypoints.size()&&safe;++segment){const auto &from=waypoints[segment-1],&to=waypoints[segment];double span=0.;for(size_t k=0;k<6;++k)span=std::max(span,std::abs(to[k]-from[k]));int steps=std::max(1,int(std::ceil(span/.005)));
       for(int i=(segment==1?0:1);i<=steps&&safe;++i){if(expired())return false;auto state=start;std::vector<double> q(6);for(size_t k=0;k<6;++k)q[k]=from[k]+(to[k]-from[k])*double(i)/steps;state.setJointGroupPositions(jmg,q);state.update();safe=state.satisfiesBounds()&&!check_scene->isStateColliding(state,"",false);const auto *payload=state.getAttachedBody(payloadId(node_));if(!payload||payload->getGlobalCollisionBodyTransforms().empty()||payload->getGlobalCollisionBodyTransforms().front().linear()(2,2)<std::cos(5.*M_PI/180.))safe=false;if(safe)path.addSuffixWayPoint(state,0.);}
      }
      if(!safe)continue;trajectory_processing::TimeOptimalTrajectoryGeneration timing(.0001,.02,.00001);if(!timing.computeTimeStamps(path,.05,.05))continue;path.getRobotTrajectoryMsg(transfer.trajectory);found=true;RCLCPP_INFO(node_->get_logger(),"Counter checked wrist-family transition: q5=0 coordination, sign%d, via q2=%.4f q3=%.4f; all5mrad states collision/cap-up checked; exact PVA follows",flip_sign,candidate.first,candidate.second);break;
     }
     if(!found){++rejected[8];record_candidate(seed,height,"transfer",high);continue;}
    }else if(!verify_current&&transfer_planner=="SYNC_JOINT_LINE") {
     if(!counter){++rejected[8];record_candidate(seed,height,"transfer",high);continue;}
     auto check_scene=std::make_shared<planning_scene::PlanningScene>(model);check_scene->setPlanningSceneMsg(message);std::vector<double> initial;start.copyJointGroupPositions(jmg,initial);double span=0.;for(size_t k=0;k<initial.size();++k)span=std::max(span,std::abs(positions[k]-initial[k]));const int steps=std::max(1,int(std::ceil(span/.005)));robot_trajectory::RobotTrajectory path(model,"robot_arm");bool safe=true;
     for(int i=0;i<=steps&&safe;++i){auto state=start;std::vector<double> q(6);for(size_t k=0;k<q.size();++k)q[k]=initial[k]+(positions[k]-initial[k])*double(i)/steps;state.setJointGroupPositions(jmg,q);state.update();safe=state.satisfiesBounds()&&!check_scene->isStateColliding(state,"",false);const auto *payload=state.getAttachedBody(payloadId(node_));if(!payload||payload->getGlobalCollisionBodyTransforms().empty()||payload->getGlobalCollisionBodyTransforms().front().linear()(2,2)<std::cos(5.*M_PI/180.))safe=false;if(safe)path.addSuffixWayPoint(state,0.);}
     if(!safe){++rejected[8];record_candidate(seed,height,"transfer",high);continue;}trajectory_processing::TimeOptimalTrajectoryGeneration timing(.0001,.02,.00001);if(!timing.computeTimeStamps(path,.05,.05)){++rejected[8];record_candidate(seed,height,"transfer",high);continue;}path.getRobotTrajectoryMsg(transfer.trajectory);RCLCPP_INFO(node_->get_logger(),"Counter transfer: fully collision/cap-up checked5mrad joint line plus MoveIt TOTG, synchronized derivatives; exact path execution required");
    }else if(!verify_current&&transfer_planner=="SEEDED_CARTESIAN") {
     if(!counter){++rejected[8];record_candidate(seed,height,"transfer",high);continue;}
     // Preserve the measured starting IK branch. Pilz's independent Cartesian
     // solves produced discontinuous elbow branches; never relax joint limits.
     auto cart_scene=std::make_shared<planning_scene::PlanningScene>(model);cart_scene->setPlanningSceneMsg(message);auto state=start;auto begin=state.getGlobalLinkTransform("ur5e_tool0");Eigen::Quaterniond qa(begin.linear()),qb(above.linear());
     if(qa.angularDistance(qb)>.02){RCLCPP_INFO(node_->get_logger(),"SeedCartesian rejects orientation difference %.6f",qa.angularDistance(qb));++rejected[8];record_candidate(seed,height,"transfer",high);continue;}
     robot_trajectory::RobotTrajectory path(model,"robot_arm");path.addSuffixWayPoint(state,0.);bool connected=true;const int steps=std::max(1,int(std::ceil((above.translation()-begin.translation()).norm()/.005)));
     auto cv=[&](moveit::core::RobotState *s,const moveit::core::JointModelGroup *g,const double *q){s->setJointGroupPositions(g,q);s->update();return s->satisfiesBounds()&&!cart_scene->isStateColliding(*s,"",false);};
     for(int i=1;i<=steps&&connected;++i){const double alpha=double(i)/steps;Eigen::Isometry3d waypoint=Eigen::Isometry3d::Identity();waypoint.translation()=begin.translation()+(above.translation()-begin.translation())*alpha;waypoint.linear()=qa.slerp(alpha,qb).toRotationMatrix();std::vector<double> before,after;state.copyJointGroupPositions(jmg,before);if(!state.setFromIK(jmg,waypoint,"ur5e_tool0",.05,cv)){connected=false;break;}state.copyJointGroupPositions(jmg,after);for(size_t k=0;k<after.size();++k)if(std::abs(after[k]-before[k])>.20)connected=false;if(connected)path.addSuffixWayPoint(state,0.);}
     if(!connected){RCLCPP_INFO(node_->get_logger(),"SeedCartesian rejects IK/jump/collision on connected path");++rejected[8];record_candidate(seed,height,"transfer",high);continue;}std::vector<double> actual;state.copyJointGroupPositions(jmg,actual);double difference=0.;for(size_t k=0;k<actual.size();++k)difference=std::max(difference,std::abs(actual[k]-positions[k]));if(difference>.001){RCLCPP_INFO(node_->get_logger(),"SeedCartesian endpoint branch difference %.6f",difference);++rejected[8];record_candidate(seed,height,"transfer",high);continue;}
     trajectory_processing::TimeOptimalTrajectoryGeneration timing(.001,.02,.0001);if(!timing.computeTimeStamps(path,.05,.05)){++rejected[8];record_candidate(seed,height,"transfer",high);continue;}path.getRobotTrajectoryMsg(transfer.trajectory);RCLCPP_INFO(node_->get_logger(),"Counter transfer: seeded5mm Cartesian geometry plus MoveIt TOTG; exact trajectory must execute without re-IK");
    }else if(!verify_current&&!plan_transfer(transfer,false)){if(transfer_planner=="LIN"){++rejected[8];record_candidate(seed,height,"transfer",high);continue;}group_->setPlanningPipelineId("ompl");group_->setPlannerId("");if(!plan_transfer(transfer,true)){++rejected[8];record_candidate(seed,height,"transfer",high);continue;}}
    // Pilz LIN may solve the Cartesian endpoint on another IK branch even
    // when supplied a joint goal. Never confuse that endpoint with the high
    // state whose complete descent/open/retreat corridor was checked above.
    if(!verify_current){
     const auto &trajectory=transfer.trajectory.joint_trajectory;
     if(trajectory.points.empty()){++rejected[8];record_candidate(seed,height,"transfer",high);continue;}
     auto planned_high=start;planned_high.setVariablePositions(trajectory.joint_names,trajectory.points.back().positions);planned_high.update();
     std::vector<double> actual_high;planned_high.copyJointGroupPositions(jmg,actual_high);double endpoint_error=0.;
     for(size_t k=0;k<positions.size();++k)endpoint_error=std::max(endpoint_error,std::abs(actual_high[k]-positions[k]));
     if(endpoint_error>.001){RCLCPP_WARN(node_->get_logger(),"Stage3 rejects transfer endpoint on different IK branch: max joint error %.6f rad",endpoint_error);++rejected[8];record_candidate(seed,height,"transfer",high);continue;}
    }
    if(!verify_current&&kitchenPayload(node_).enabled&&!checkNativeQuintic(node_,model,transfer.trajectory,native_scene_reader,transfer_planner=="SEEDED_CARTESIAN",0.,0.,isolated_scene)){++rejected[8];record_candidate(seed,height,"transfer",high);continue;}
    if(!verify_current&&transfer_padding>0.){
     if(!checkNativeQuintic(node_,model,transfer.trajectory,native_scene_reader,transfer_planner=="SEEDED_CARTESIAN",transfer_padding,.005,isolated_scene)){RCLCPP_WARN(node_->get_logger(),"Short transfer rejected by unchanged radial%.3fm/axial5mm envelope under native PVA spline",transfer_padding);++rejected[8];record_candidate(seed,height,"transfer",high);continue;}
    }
    if(expired())return false;
    if(reduced_allowed){
      solution.checked_opening_={left,right,left_open,right_open};
      RCLCPP_INFO(node_->get_logger(),"Checked tea opening aperture %.6f m (nominal %.6f m)",
        .01+left_open+right_open,.01+left+right+2*max_increment);
    }
    record_candidate(seed,height,"passed",high);
    std::ostringstream text;text<<std::setprecision(17);for(size_t i=0;i<positions.size();++i){if(i)text<<';';text<<positions[i];}solution.joints_=text.str();solution.transfer_=transfer.trajectory;solution.offset_=height-target.pose.position.z;solution.release_=target;solution.clearance_=target;solution.withdraw_=target;solution.clearance_.pose.position.x=clear.translation().x();solution.clearance_.pose.position.y=clear.translation().y();solution.clearance_.pose.position.z=clear.translation().z();solution.withdraw_.pose.position.x=withdraw.translation().x();solution.withdraw_.pose.position.y=withdraw.translation().y();solution.withdraw_.pose.position.z=withdraw.translation().z();
    if(kitchenPayload(node_).enabled){if(const char *folder=std::getenv("GRASP_EVIDENCE")){std::filesystem::path root(folder);if(isWorkspaceEvidencePath(root)){auto name=root/("kitchen_placement_"+std::to_string(std::chrono::steady_clock::now().time_since_epoch().count()));nlohmann::json report={{"transfer_method",transfer_planner},{"passed",true},{"high_joints",positions},{"release_xyz",{tcp.translation().x(),tcp.translation().y(),tcp.translation().z()}},{"clearance_xyz",{clear.translation().x(),clear.translation().y(),clear.translation().z()}},{"withdraw_xyz",{withdraw.translation().x(),withdraw.translation().y(),withdraw.translation().z()}},{"retreat_height",retreat_height},{"sampling","5mm Cartesian,12opening states,161stow states; transfer joint samples<=.01rad"},{"transfer_padding",transfer_padding}};std::ofstream(name.string()+".json")<<report.dump(2);std::ofstream(name.string()+"_scene.yaml")<<rosidl_generator_traits::to_yaml(message);std::ofstream(name.string()+"_transfer.yaml")<<rosidl_generator_traits::to_yaml(transfer.trajectory);}}}
    RCLCPP_INFO(node_->get_logger(),"Stage3 COMPLETE placement checked: seed %d height %.3f verify_current=%d planning_wall=%.6f; attached approach/descent, 12 opening states, released-payload retreat, 161 stow states; no ACM changes",seed,height,int(verify_current),std::chrono::duration<double>(std::chrono::steady_clock::now()-planning_start).count());return true;
   }
  }
  if(search_exhausted)*search_exhausted=!expired();
  RCLCPP_WARN(node_->get_logger(),"Stage3 placement rejection counts releaseIK=%d high=%d descent=%d opening=%d detach=%d released=%d retreat=%d stow=%d transfer=%d",rejected[0],rejected[1],rejected[2],rejected[3],rejected[4],rejected[5],rejected[6],rejected[7],rejected[8]);return false;
}
}  // namespace

bool checkFuturePlacement(
  const rclcpp::Node::SharedPtr &node,
  const std::shared_ptr<moveit::planning_interface::MoveGroupInterface> &group,
  const moveit_msgs::msg::PlanningScene &scene,
  const geometry_msgs::msg::PoseStamped &model_frame_goal,
  const std::string &transfer_planner,double contact_width_m,
  std::chrono::steady_clock::time_point deadline,bool &search_exhausted)
{
  search_exhausted=false;
  PlacementInput input;
  input.target=model_frame_goal;
  input.transfer_planner=transfer_planner;
  input.transfer_padding=.020;
  input.retreat_height=.80;
  input.clearance=true;
  input.preserve_center=true;
  PlacementSolution discarded;
  return evaluatePlacement(node,group,nullptr,{},input,discarded,&scene,contact_width_m,deadline,
    &search_exhausted);
}

PlanPlace::PlanPlace(const std::string &name,const BT::NodeConfig &cfg):BT::StatefulActionNode(name,cfg),node_(cfg.blackboard->get<rclcpp::Node::SharedPtr>("node")),transforms_(missionTransforms(cfg.blackboard,node_->get_clock())){group_=std::make_shared<moveit::planning_interface::MoveGroupInterface>(node_,"robot_arm");group_->startStateMonitor();}
BT::PortsList PlanPlace::providedPorts(){return {BT::OutputPort<std::vector<double>>("checked_opening"),BT::OutputPort<moveit_msgs::msg::RobotTrajectory>("checked_transfer"),BT::InputPort<double>("transfer_padding",0.,"Radial held-payload uncertainty margin during high transfer only"),BT::InputPort<bool>("supported_release",false,"Fresh physical container-floor contact"),BT::InputPort<geometry_msgs::msg::PoseStamped>("release_reference"),BT::InputPort<bool>("release_from_current",false,"Recheck the physically supported current TCP without moving to the old map goal"),BT::InputPort<double>("retreat_height",0.,"Minimum checked withdrawal TCP height"),BT::InputPort<double>("grasp_height_offset",0.,"TCP height above held cylinder centre"),BT::InputPort<geometry_msgs::msg::PoseStamped>("target_pose"),BT::InputPort<bool>("preserve_grip_center",false,"Check equal-increment release opening"),BT::InputPort<std::string>("transfer_planner","PTP","Planner checked for held transfer to high waypoint"),BT::InputPort<bool>("clearance_retreat",false,"Check short outward release clearance before vertical retreat"),BT::OutputPort<geometry_msgs::msg::PoseStamped>("clearance_pose"),BT::OutputPort<geometry_msgs::msg::PoseStamped>("withdraw_pose"),BT::InputPort<bool>("verify_from_current",false,"Recheck measured held geometry from the actual high waypoint"),BT::OutputPort<std::string>("approach_joints"),BT::OutputPort<double>("approach_offset"),BT::OutputPort<geometry_msgs::msg::PoseStamped>("release_pose")};}
BT::NodeStatus PlanPlace::onStart(){
 transfer_=moveit_msgs::msg::RobotTrajectory{};
 checked_opening_.clear();
 auto target=getInput<geometry_msgs::msg::PoseStamped>("target_pose").value();
 const double high_clearance=node_->get_parameter_or<double>("continuous_preplacement_clearance",.02),withdraw_distance=node_->get_parameter_or<double>("continuous_counter_withdrawal",.18);if(!std::isfinite(high_clearance)||high_clearance<.02||high_clearance>.20||!std::isfinite(withdraw_distance)||withdraw_distance<.15||withdraw_distance>.40)return BT::NodeStatus::FAILURE;
 const double retreat_height=getInput<double>("retreat_height").value();if(!std::isfinite(retreat_height)||retreat_height<0.||retreat_height>1.2)return BT::NodeStatus::FAILURE;
 const bool preserve_center=getInput<bool>("preserve_grip_center").value();
 const double transfer_padding=getInput<double>("transfer_padding").value();if(!std::isfinite(transfer_padding)||transfer_padding<0||transfer_padding>.025)return BT::NodeStatus::FAILURE;
 const auto transfer_planner=getInput<std::string>("transfer_planner").value();
 const bool clearance=getInput<bool>("clearance_retreat").value();
 const bool supported_release=getInput<bool>("supported_release").value();geometry_msgs::msg::PoseStamped release_reference;const bool has_reference=getInput("release_reference",release_reference).has_value();
 const bool release_current=getInput<bool>("release_from_current").value();
 const bool verify_current=getInput<bool>("verify_from_current").value();
 const double grasp_height=getInput<double>("grasp_height_offset").value();if(!std::isfinite(grasp_height)||grasp_height<0.||grasp_height>.15)return BT::NodeStatus::FAILURE;
 future_=std::async(std::launch::async,[this,target,verify_current,clearance,transfer_padding,transfer_planner,preserve_center,grasp_height,retreat_height,release_current,supported_release,release_reference,has_reference]()mutable{
  std::shared_ptr<PlanningSceneReader> native_scene_reader;
  (void)config().blackboard->get("scene_reader", native_scene_reader);

  PlacementInput input{target,release_reference,transfer_planner,transfer_padding,grasp_height,retreat_height,
    verify_current,clearance,preserve_center,release_current,supported_release,has_reference};
  PlacementSolution solution;
  if(!evaluatePlacement(node_,group_,&transforms_->buffer,native_scene_reader,input,solution))return false;
  joints_=std::move(solution.joints_);
  transfer_=std::move(solution.transfer_);
  checked_opening_=std::move(solution.checked_opening_);
  offset_=solution.offset_;
  release_=std::move(solution.release_);
  clearance_=std::move(solution.clearance_);
  withdraw_=std::move(solution.withdraw_);
  return true;
 });return BT::NodeStatus::RUNNING;
}
BT::NodeStatus PlanPlace::onRunning(){if(future_.wait_for(std::chrono::seconds(0))!=std::future_status::ready)return BT::NodeStatus::RUNNING;try{if(future_.get()){setOutput("checked_opening",checked_opening_);setOutput("checked_transfer",transfer_);setOutput("approach_joints",joints_);setOutput("approach_offset",offset_);setOutput("release_pose",release_);setOutput("clearance_pose",clearance_);setOutput("withdraw_pose",withdraw_);return BT::NodeStatus::SUCCESS;}}catch(const std::exception &e){RCLCPP_ERROR(node_->get_logger(),"Stage3 placement preflight %s",e.what());}reportFailure(config().blackboard,"No complete collision-free placement/release/retreat path",10);return BT::NodeStatus::FAILURE;}
void PlanPlace::onHalted(){if(future_.valid())future_.wait();}
}
