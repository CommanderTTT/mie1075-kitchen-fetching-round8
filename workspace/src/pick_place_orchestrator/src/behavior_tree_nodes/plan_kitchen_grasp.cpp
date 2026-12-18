#include "pick_place_orchestrator/grasp_scene_revision.hpp"
#include "pick_place_orchestrator/arm_execution_channel.hpp"
#include "pick_place_orchestrator/planning_scene_reader.hpp"
#include "pick_place_orchestrator/placement_preview.hpp"
#include "pick_place_orchestrator/evidence_paths.hpp"
#include "base_placement_optimizer/decision_ranker.hpp"
#include <algorithm>
#include <Eigen/SVD>
#include <chrono>
#include <cstdlib>
#include <string_view>
#include <limits>
#include <stdexcept>
#include <memory>
#include <numeric>
#include <tuple>
#include <optional>
#include <moveit/transforms/transforms.hpp>
#include <array>
#include <moveit/robot_model/revolute_joint_model.hpp>
#include "pick_place_orchestrator/perception_acquire.hpp"
#include "pick_place_orchestrator/kitchen_payload.hpp"
#include <moveit/planning_scene/planning_scene.hpp>
#include <moveit/robot_state/conversions.hpp>
#include <joint_trajectory_controller/trajectory.hpp>
#include <moveit_msgs/srv/get_planning_scene.hpp>
#include <nlohmann/json.hpp>
#include <fstream>
#include <filesystem>
#include <sstream>
#include <iomanip>
#include <random>
#include <moveit/planning_pipeline/planning_pipeline.hpp>
namespace pick_place_orchestrator {
namespace {
class UnconfirmedGraspScene : public std::runtime_error
{
public:
 using std::runtime_error::runtime_error;
};
}
PlanKitchenGrasp::PlanKitchenGrasp(const std::string &n,const BT::NodeConfig &c):BT::StatefulActionNode(n,c),node_(c.blackboard->get<rclcpp::Node::SharedPtr>("node")) {group_=std::make_shared<moveit::planning_interface::MoveGroupInterface>(node_,"robot_arm");group_->startStateMonitor();}
BT::PortsList PlanKitchenGrasp::providedPorts(){return {BT::InputPort<geometry_msgs::msg::PoseStamped>("target_pose"),BT::InputPort<bool>("require_transport",true,"Check named transport transition as well as pickup"),BT::InputPort<bool>("check_base_only",false,"Preview a fallback base in a private scene"),
  BT::InputPort<geometry_msgs::msg::PoseStamped>("fallback_base"),
  BT::InputPort<std::vector<geometry_msgs::msg::PoseStamped>>("preview_bases"),
  BT::InputPort<std::vector<int32_t>>("preview_ids"),
  BT::OutputPort<geometry_msgs::msg::PoseStamped>("chosen_base"),
  BT::OutputPort<moveit_msgs::msg::RobotTrajectory>("grasp_trajectory"),
  BT::OutputPort<std::string>("pregrasp_joints"),BT::OutputPort<std::string>("grasp_joints"),BT::OutputPort<std::string>("lift_joints"),BT::OutputPort<std::string>("lift_via_joints"),BT::OutputPort<bool>("lift_via_required"),BT::OutputPort<std::string>("transport_joints")};}
BT::NodeStatus PlanKitchenGrasp::onStart(){auto target=getInput<geometry_msgs::msg::PoseStamped>("target_pose").value();bool require_transport=getInput<bool>("require_transport").value();
 pickup_plan_halt_.store(false);
 lift_via_joints_.clear();
 checked_grasp_trajectory_={};
 preview_only_=getInput<bool>("check_base_only").value();
 const char *enabled=std::getenv("MIE1075_R4_BASE_LOOKAHEAD");
 if(preview_only_ && !(enabled && std::string_view(enabled)=="1")){
   const auto fallback=getInput<geometry_msgs::msg::PoseStamped>("fallback_base");
   if(!fallback)return BT::NodeStatus::FAILURE;
   setOutput("chosen_base",fallback.value());
   return BT::NodeStatus::SUCCESS;
 }
 const char *replan_option=std::getenv("MIE1075_R5_SALT_SCENE_REPLAN");
 const bool salt_replan=replan_option && std::string_view(replan_option)=="1" &&
   kitchenPayload(node_).target_class=="salt_jar";
 const char *lateral_option=std::getenv("MIE1075_R5_PREVIEW_LATERAL_FIRST");
 const bool lateral_probe=lateral_option && std::string_view(lateral_option)=="1" &&
   kitchenPayload(node_).target_class=="tea_box";
 bool offline=false;
 if(std::string_view(node_->get_name())=="snapshot_grasp_probe")
   (void)config().blackboard->get("offline_enumeration",offline);
 std::vector<geometry_msgs::msg::PoseStamped> bases;
 std::vector<int32_t> base_ids;
 if(preview_only_ && (!getInput("preview_bases",bases) || !getInput("preview_ids",base_ids) ||
    bases.empty() || bases.size()>((offline||salt_replan||lateral_probe)?4u:3u) || bases.size()!=base_ids.size())){
   reportFailure(config().blackboard,"No footprint-screened base preview alternatives",4);
   return BT::NodeStatus::FAILURE;
 }
 updateBlackboardFeedback(config().blackboard,"PICK_PHASE","PLAN_KITCHEN_GRASP",4);
 future_=std::async(std::launch::async,[this,target,require_transport,bases,base_ids,offline,salt_replan](){
  const auto preview_deadline=std::chrono::steady_clock::now()+std::chrono::seconds(offline?180:15);
  const auto plan_at=[&](const geometry_msgs::msg::PoseStamped *base_goal,int base_id){
  const auto spec=kitchenPayload(node_);if(!spec.enabled)return false;const bool top=node_->get_parameter("kitchen_grasp_style").as_string()=="top";const double height=node_->get_parameter("kitchen_grasp_height").as_double();
  auto current=group_->getCurrentState(2.);if(!current)return false;auto model=group_->getRobotModel();auto jmg=model->getJointModelGroup("robot_arm");
  std::shared_ptr<PlanningSceneReader> reader;
  (void)config().blackboard->get("scene_reader", reader);
  auto snapshot = readPlanningScene(node_, reader, "connected_grasp_scene", 1023, 1);
  if (!snapshot) throw UnconfirmedGraspScene("Planning scene unavailable before connected grasp");
  auto msg = std::move(*snapshot);
  planning_scene::PlanningScene scene(model);scene.setPlanningSceneMsg(msg);scene.setCurrentState(*current);
  if(base_goal){
    if(target.header.frame_id!="map" || base_goal->header.frame_id!=target.header.frame_id ||
       !scene.knowsFrameTransform("map") || !msg.world.octomap.octomap.data.empty() ||
       !msg.robot_state.attached_collision_objects.empty())return false;
    Eigen::Isometry3d map_T_candidate=Eigen::Isometry3d::Identity();
    const auto &p=base_goal->pose.position;
    const auto &q=base_goal->pose.orientation;
    map_T_candidate.translation()=Eigen::Vector3d(p.x,p.y,p.z);
    map_T_candidate.linear()=Eigen::Quaterniond(q.w,q.x,q.y,q.z).normalized().toRotationMatrix();
    const Eigen::Isometry3d candidate_T_map=map_T_candidate.inverse();
    const Eigen::Isometry3d change=candidate_T_map*scene.getFrameTransform("map").inverse();
    for(const auto &id:scene.getWorld()->getObjectIds()){
      if(!scene.getWorldNonConst()->moveObject(id,change))return false;
    }
    auto transforms=scene.getTransforms().getAllTransforms();
    for(auto &[name,transform]:transforms){
      if(name!=scene.getPlanningFrame())transform=change*transform;
    }
    scene.getTransformsNonConst().setAllTransforms(transforms);
    scene.getPlanningSceneMsg(msg);
  }
  // Only intentional finger-object contact. The world target comes from RGB-D.
  moveit_msgs::msg::CollisionObject object;object.header=target.header;object.id=payloadId(node_);object.operation=object.ADD;shape_msgs::msg::SolidPrimitive shape=kitchenPrimitive(spec);object.primitives={shape};object.primitive_poses={target.pose};
  auto acm=scene.getAllowedCollisionMatrix();for(auto link:{"finger_left","finger_right"})acm.setEntry(payloadId(node_),link,true);
  moveit_msgs::msg::PlanningScene diff;diff.is_diff=true;diff.robot_state.is_diff=true;diff.world.collision_objects={object};acm.getMessage(diff.allowed_collision_matrix);if(!base_goal && !offline && !applyPlanningSceneOnce(node_,reader,diff,"observed_grasp_scene_apply"))
   throw UnconfirmedGraspScene("Observed grasp scene update was not acknowledged");
  scene.setPlanningSceneDiffMsg(diff);
  const Eigen::Isometry3d frame=scene.getFrameTransform(target.header.frame_id);Eigen::Isometry3d base=frame.inverse()*current->getGlobalLinkTransform("base_link");double yaw=std::atan2(base.linear()(1,0),base.linear()(0,0));
  if(spec.shape=="box"){const auto &q=target.pose.orientation;double box_yaw=std::atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z));double face=box_yaw+M_PI/2;while(face-yaw>M_PI/2)face-=M_PI;while(face-yaw<-M_PI/2)face+=M_PI;yaw=face;}
  auto pose=[&](double back,double up,double approach_yaw){Eigen::Isometry3d p=Eigen::Isometry3d::Identity();p.translation()=Eigen::Vector3d(target.pose.position.x-back*std::cos(approach_yaw),target.pose.position.y-back*std::sin(approach_yaw),target.pose.position.z+up);p.linear()=Eigen::Quaterniond(.7071067811865476*std::cos(approach_yaw/2),-.7071067811865476*std::sin(approach_yaw/2),.7071067811865476*std::cos(approach_yaw/2),.7071067811865476*std::sin(approach_yaw/2)).toRotationMatrix();if(top)p.linear()=(Eigen::AngleAxisd(approach_yaw,Eigen::Vector3d::UnitZ())*Eigen::AngleAxisd(M_PI,Eigen::Vector3d::UnitX())).toRotationMatrix();return Eigen::Isometry3d(frame*p);};
  const bool jar=spec.target_class=="salt_jar";const double top_lift=jar?.10:.06;
  nlohmann::json report={{"class",spec.target_class},{"grasp_style",top?"top":"side"},{"tcp_height_offset",height},{"target",{target.pose.position.x,target.pose.position.y,target.pose.position.z}},{"frame",target.header.frame_id},{"stamp_sec",rclcpp::Time(target.header.stamp).seconds()},{"yaw",yaw},{"max_dt_s",.005},{"max_joint_step_rad",.01},{"passed",false},{"candidates",nlohmann::json::array()}};
  report["base_preview"]=base_goal!=nullptr;
  if(base_goal){
    report["base_preview_candidate_id"]=base_id;
    const Eigen::Vector3d relative=frame*Eigen::Vector3d(target.pose.position.x,target.pose.position.y,target.pose.position.z);
    report["base_preview_target_model_xyz_m"]={relative.x(),relative.y(),relative.z()};
    report["base_preview_map_pose"]={base_goal->pose.position.x,base_goal->pose.position.y,
      base_goal->pose.orientation.z,base_goal->pose.orientation.w};
  }
  const char * evidence_folder=std::getenv("GRASP_EVIDENCE");if(!evidence_folder)return false;auto root=std::filesystem::path(evidence_folder);if(!isWorkspaceEvidencePath(root))return false;auto prefix=root/("kitchen_connected_"+std::to_string(std::chrono::steady_clock::now().time_since_epoch().count()));
  auto save=[&](){std::ofstream(prefix.string()+".json")<<report.dump(2);};std::ofstream(prefix.string()+"_scene.yaml")<<rosidl_generator_traits::to_yaml(msg);
  auto valid=[&scene](moveit::core::RobotState *s,const moveit::core::JointModelGroup *g,const double *q){s->setJointGroupPositions(g,q);s->update();return s->satisfiesBounds(g)&&!scene.isStateColliding(*s);};
  // Seed joint angles only, from the saved successful nominal-lift IK branch.
  // No object/spawn coordinates are used as runtime inputs.
  std::vector<std::vector<double>> seeds={{-2.80,-2.18,-1.23,-2.87,-1.35,-1.57079632679},{-2.73,-1.84,-1.73,-2.71,-1.29,-1.57079632679}};std::vector<double> actual;current->copyJointGroupPositions(jmg,actual);seeds.push_back(actual);std::mt19937 rng(10752771);std::uniform_real_distribution<double> random(-3.1,3.1);for(int i=0;i<7;++i){std::vector<double> q(6);for(auto &v:q)v=random(rng);q[1]=-std::abs(q[1]);seeds.push_back(q);}
  struct Geometry { double yaw_offset; double pregrasp_back; };
  const double nominal_back=top?(jar?.08:.04):.20;
  const double yaw_offset=(!top && spec.shape!="box") ? .16 : 0.;
  const char * tea_face_option=std::getenv("MIE1075_R2_TEA_NARROW_FACE");
  const bool tea_faces=!top && spec.target_class=="tea_box" && tea_face_option &&
                       std::string(tea_face_option)=="1";
  const double base_heading=std::atan2(base.linear()(1,0),base.linear()(0,0));
  const double narrow_positive=M_PI/2;
  const double narrow_offset=std::cos(yaw+narrow_positive-base_heading)>=0. ? narrow_positive : -narrow_positive;
  // Keep the original approach and use four candidate slots for the other
  // tea face when enabled. Both faces keep the original cuboid collision body.
  const std::array<Geometry,4> geometries{{
    {0.,nominal_back}, {0.,nominal_back-.035}, {tea_faces?narrow_offset:yaw_offset,nominal_back-.018},
    {tea_faces?narrow_offset:-yaw_offset,nominal_back-.050}
  }};
  const char * reference_geometry=std::getenv("MIE1075_R2_REFERENCE_GEOMETRY");
  const bool reference_only=reference_geometry&&std::string(reference_geometry)=="1";
  const std::array<size_t,10> geometry_ids=reference_only ? std::array<size_t,10>{} :
    std::array<size_t,10>{{0,0,0,0,1,1,2,2,3,3}};
  const std::array<size_t,10> seed_ids=reference_only ?
    std::array<size_t,10>{{0,1,2,3,4,5,6,7,8,9}} :
    std::array<size_t,10>{{0,1,2,3,3,0,3,1,3,2}};
  report["geometry_mode"]=reference_only?"reference_only":"expanded";
  report["connected_validator_version"]="r3_legal_predecessor_continuation_v1";
  report["continuation_jump_limit_rad"]=.50;
  const auto names=jmg->getVariableNames();
  report["current_joint_positions"]=actual;
  const auto &orientation=target.pose.orientation;
  report["target_orientation_xyzw"]={orientation.x,orientation.y,orientation.z,orientation.w};
  std::ofstream(prefix.string()+"_scene_diff.yaml")<<rosidl_generator_traits::to_yaml(diff);
  report["joint_names"]=names;
  report["scene_snapshot"]=prefix.filename().string()+"_scene.yaml";
  report["target_to_model_frame"]=nlohmann::json::array();
  for(int i=0;i<4;++i)for(int j=0;j<4;++j)report["target_to_model_frame"].push_back(frame.matrix()(i,j));
  report["observation_age_sim_s"]=(node_->now()-rclcpp::Time(target.header.stamp)).seconds();
  for(const auto &name:names){
    const auto &b=model->getVariableBounds(name);
    report["joint_bounds"][name]={{"position_bounded",b.position_bounded_},{"position_min",b.min_position_},
      {"position_max",b.max_position_},{"velocity_max",b.max_velocity_},{"acceleration_max",b.max_acceleration_}};
  }
  auto represent_near=[&](moveit::core::RobotState &state,const moveit::core::RobotState &reference){
    for(const auto &name:names){
      const auto *joint=model->getJointOfVariable(name);
      if(joint->getType()!=moveit::core::JointModel::REVOLUTE)continue;
      const auto &b=model->getVariableBounds(name);
      const double input=state.getVariablePosition(name), ref=reference.getVariablePosition(name);
      double best=input;
      double distance=std::numeric_limits<double>::infinity();
      for(int turn=-2;turn<=2;++turn){
        const double v=input+turn*2*M_PI;
        const double delta=std::abs(v-ref);
        if((!b.position_bounded_||(v>=b.min_position_&&v<=b.max_position_))&&delta<distance){
          best=v;
          distance=delta;
        }
      }
      state.setVariablePosition(name,best);
    }
    state.update();
  };
  auto held_at=[&](const moveit::core::RobotState &grasp){
    moveit_msgs::msg::AttachedCollisionObject held;
    held.link_name="ur5e_tool0";
    held.touch_links={"finger_left","finger_right","ur5e_tool0","ur5e_flange"};
    held.object.id=payloadId(node_);
    held.object.header.frame_id="ur5e_tool0";
    held.object.operation=held.object.ADD;
    held.object.primitives={shape};
    Eigen::Isometry3d observed=Eigen::Isometry3d::Identity();
    observed.translation()=Eigen::Vector3d(target.pose.position.x,target.pose.position.y,target.pose.position.z);
    const auto & q=target.pose.orientation;
    observed.linear()=Eigen::Quaterniond(q.w,q.x,q.y,q.z).normalized().toRotationMatrix();
    const Eigen::Isometry3d relative=grasp.getGlobalLinkTransform("ur5e_tool0").inverse()*frame*observed;
    geometry_msgs::msg::Pose local;
    local.position.x=relative.translation().x();
    local.position.y=relative.translation().y();
    local.position.z=relative.translation().z();
    const Eigen::Quaterniond rotation(relative.linear());
    local.orientation.x=rotation.x();
    local.orientation.y=rotation.y();
    local.orientation.z=rotation.z();
    local.orientation.w=rotation.w();
    held.object.primitive_poses={local};
    return held;
  };
  auto offline_candidate_deadline=std::chrono::steady_clock::time_point::max();
  const auto candidate_expired=[&](){
    return offline && std::chrono::steady_clock::now()>=offline_candidate_deadline;
  };
  auto continue_ik=[&](moveit::core::RobotState &state,const Eigen::Isometry3d &goal,
                       const planning_scene::PlanningScene &ik_scene,nlohmann::json &diagnostic){
    const Eigen::Isometry3d from=state.getGlobalLinkTransform("ur5e_tool0");
    const int count=std::max(1,int(std::ceil((goal.translation()-from.translation()).norm()/.025)));
    const auto interpolate=[&](double t){
      Eigen::Isometry3d waypoint=Eigen::Isometry3d::Identity();
      waypoint.translation()=(1.-t)*from.translation()+t*goal.translation();
      waypoint.linear()=Eigen::Quaterniond(from.linear()).slerp(t,Eigen::Quaterniond(goal.linear())).toRotationMatrix();
      return waypoint;
    };
    const bool adaptive=std::getenv("MIE1075_R4_SUBDIVIDE_IK") &&
      std::string_view(std::getenv("MIE1075_R4_SUBDIVIDE_IK"))=="1";
    unsigned added_solves=0;
    unsigned rescued_intervals=0;
    const auto begin=std::chrono::steady_clock::now();
    int i=1;
    const auto solve=[&](double t,nlohmann::json &failure){
      if(candidate_expired()){
        failure={{"reason","offline candidate deadline"},{"before_trajectory_generated",true}};
        return false;
      }
      const auto waypoint=interpolate(t);
      const auto predecessor=state;
      unsigned checked=0, invalid_bounds=0, in_collision=0, noncontinuous=0;
      nlohmann::json last_rejected;
      nlohmann::json trial_states=nlohmann::json::array();
      const auto solve_start=std::chrono::steady_clock::now();
      auto record_trial=[&](const moveit::core::RobotState &candidate,const char *gate){
        if(trial_states.size()>=32)return;
        std::vector<double> joints;
        candidate.copyJointGroupPositions(jmg,joints);
        const auto &fk=candidate.getGlobalLinkTransform("ur5e_tool0");
        trial_states.push_back({{"first_rejecting_gate",gate},{"joint_positions_rad",joints},
          {"position_residual_m",(fk.translation()-waypoint.translation()).norm()},
          {"rotation_residual_rad",Eigen::AngleAxisd(waypoint.linear().transpose()*fk.linear()).angle()}});
      };
      const auto jump=[&](const moveit::core::RobotState &candidate) {
        return std::find_if(names.begin(),names.end(),[&](const std::string &name) {
          return std::abs(candidate.getVariablePosition(name)-
            predecessor.getVariablePosition(name))>.50;
        });
      };
      const auto jump_record=[&](const moveit::core::RobotState &candidate,const std::string &name) {
        return nlohmann::json{{"reason","connected_joint_jump"},{"joint",name},
          {"previous_rad",predecessor.getVariablePosition(name)},
          {"solved_rad",candidate.getVariablePosition(name)},{"delta_limit_rad",.50}};
      };
      const auto waypoint_valid=[&](moveit::core::RobotState *candidate,
                                    const moveit::core::JointModelGroup *group,const double *q){
        ++checked;
        candidate->setJointGroupPositions(group,q);
        represent_near(*candidate,predecessor);
        if(!candidate->satisfiesBounds(group)){
          ++invalid_bounds;
          record_trial(*candidate,"bounds");
          for(const auto &name:names){
            const auto &limits=model->getVariableBounds(name);
            const double angle=candidate->getVariablePosition(name);
            if(limits.position_bounded_&&(angle<limits.min_position_||angle>limits.max_position_)){
              last_rejected={{"reason","joint_bounds"},{"joint",name},{"position_rad",angle},
                             {"min_rad",limits.min_position_},{"max_rad",limits.max_position_}};
              break;
            }
          }
          return false;
        }
        const auto discontinuity=jump(*candidate);
        if(discontinuity!=names.end()){
          ++noncontinuous;
          record_trial(*candidate,"continuity");
          last_rejected=jump_record(*candidate,*discontinuity);
          return false;
        }
        if(!ik_scene.isStateColliding(*candidate))return true;
        ++in_collision;
          record_trial(*candidate,"collision");
        collision_detection::CollisionRequest request;
        collision_detection::CollisionResult result;
        request.contacts=true;
        request.max_contacts=8;
        request.max_contacts_per_pair=1;
        ik_scene.checkCollision(request,result,*candidate);
        last_rejected={{"reason","scene_collision"},{"pairs",nlohmann::json::array()}};
        for(const auto &[pair,contacts]:result.contacts){
          for(const auto &contact:contacts){
            last_rejected["pairs"].push_back({{"body1",pair.first},{"body2",pair.second},
                                               {"depth_m",contact.depth}});
          }
        }
        return false;
      };
      auto record=[&](const char *reason){
        std::vector<double> previous;
        predecessor.copyJointGroupPositions(jmg,previous);
        const Eigen::Quaterniond orientation(waypoint.linear());
        Eigen::MatrixXd jacobian;
        nlohmann::json singular_values=nullptr;
        if(predecessor.getJacobian(jmg,model->getLinkModel("ur5e_tool0"),Eigen::Vector3d::Zero(),jacobian)){
          jacobian.bottomRows(3)*=.20;
          const Eigen::JacobiSVD<Eigen::MatrixXd> svd(jacobian);
          singular_values=nlohmann::json::array();
          for(double value:svd.singularValues())singular_values.push_back(value);
        }
        std::vector<double> limit_margin;
        for(const auto &name:names){
          const auto &limit=model->getVariableBounds(name);
          const double angle=predecessor.getVariablePosition(name);
          limit_margin.push_back(std::min(angle-limit.min_position_,limit.max_position_-angle));
        }
        failure={{"reason",reason},{"path_fraction",t},{"waypoint_index",i},{"waypoint_count",count},
          {"waypoint_xyz_m",{waypoint.translation().x(),waypoint.translation().y(),waypoint.translation().z()}},
          {"waypoint_xyzw",{orientation.x(),orientation.y(),orientation.z(),orientation.w()}},
          {"predecessor_joint_positions_rad",previous},{"callback_states",checked},
          {"predecessor_joint_limit_margins_rad",limit_margin},
          {"predecessor_jacobian_singular_values_m_per_rad",singular_values},
          {"jacobian_angular_row_scale_m_per_rad",.20},
          {"trial_states_first_32",trial_states},{"solver_timeout_s",.08},
          {"solve_elapsed_wall_s",std::chrono::duration<double>(std::chrono::steady_clock::now()-solve_start).count()},
          {"callback_bounds_rejects",invalid_bounds},{"callback_collision_rejects",in_collision},
          {"callback_continuity_rejects",noncontinuous},
          {"last_callback_rejection",last_rejected},{"before_trajectory_generated",true},
          {"attached_payload",predecessor.hasAttachedBody(payloadId(node_))}};
      };
      if(!state.setFromIK(jmg,waypoint,"ur5e_tool0",.08,waypoint_valid)){
        record(checked==0?"solver returned no candidate state":"no accepted IK candidate");
        return false;
      }
      represent_near(state,predecessor);
      const auto discontinuity=jump(state);
      if(discontinuity!=names.end()){
        record("returned solution has a connected joint jump");
        failure.update(jump_record(state,*discontinuity));
        return false;
      }
      // The solver may return raw angles even when the validity callback tested
      // a legal equivalent winding. Check the exact stored state again.
      if(!state.satisfiesBounds(jmg)||ik_scene.isStateColliding(state)){
        record("returned winding failed bounds or collision recheck");
        return false;
      }
      return true;
    };
    const auto refine=[&](auto &&self,double lo,double hi,unsigned depth,
                          nlohmann::json &failure)->bool {
      if(added_solves>=6 || std::chrono::steady_clock::now()-begin>std::chrono::milliseconds(750))
        return false;
      const auto predecessor=state;
      ++added_solves;
      if(solve(hi,failure))return true;
      state=predecessor;
      if(depth==0)return false;
      const double middle=(lo+hi)/2;
      if(self(self,lo,middle,depth-1,failure) && self(self,middle,hi,depth-1,failure))
        return true;
      state=predecessor;
      return false;
    };
    for(;i<=count;++i){
      const double lo=double(i-1)/count, hi=double(i)/count;
      const auto predecessor=state;
      if(solve(hi,diagnostic))continue;
      const auto original_failure=diagnostic;
      state=predecessor;
      nlohmann::json refined_failure;
      const double middle=(lo+hi)/2;
      if(adaptive && refine(refine,lo,middle,1,refined_failure) &&
         refine(refine,middle,hi,1,refined_failure)){
        ++rescued_intervals;
        diagnostic=nullptr;
        continue;
      }
      state=predecessor;
      diagnostic=original_failure;
      diagnostic["subdivision_attempts"]=added_solves;
      diagnostic["rescued_intervals"]=rescued_intervals;
      if(!refined_failure.is_null())diagnostic["last_subdivision_rejection"]=refined_failure;
      return false;
    }
    if(adaptive)diagnostic={{"subdivision_attempts",added_solves},{"rescued_intervals",rescued_intervals}};
    return true;
  };
  std::vector<size_t> candidate_order(seeds.size());
  std::iota(candidate_order.begin(), candidate_order.end(), size_t{0});
  {
    const char * path = std::getenv("MIE1075_GRASP_RANKER");
    const auto started = std::chrono::steady_clock::now();
    const std::vector<std::string> features{
      "target_forward_m", "target_left_m", "target_height_m", "approach_relative_yaw_rad",
      "is_salt", "is_mustard", "is_tea", "pregrasp_back_m", "geometry_yaw_offset_rad", "seed_joint_travel_rad",
      "seed_wrist_1_rad", "seed_wrist_2_rad", "seed_elbow_rad"
    };
    std::unique_ptr<mie1075::DecisionRanker> ranker;
    if (path && *path) {
      ranker = std::make_unique<mie1075::DecisionRanker>(
        path, "r2_connected_geometry_v1", features);
    }
    const double base_yaw = std::atan2(base.linear()(1,0), base.linear()(0,0));
    const Eigen::Vector3d target_in_base = base.inverse() * Eigen::Vector3d(
      target.pose.position.x, target.pose.position.y, target.pose.position.z);
    std::vector<double> scores;
    nlohmann::json ranking = nlohmann::json::array();
    for (size_t c = 0; c < seeds.size(); ++c) {
      double distance_squared = 0.;
      for (size_t k = 0; k < actual.size(); ++k) {
        const double distance = std::remainder(seeds[seed_ids[c]][k] - actual[k], 2 * M_PI);
        distance_squared += distance * distance;
      }
      const std::vector<double> vector{
        target_in_base.x(), target_in_base.y(), target_in_base.z(),
        std::remainder(yaw - base_yaw, 2 * M_PI), double(spec.target_class == "salt_jar"),
        double(spec.target_class == "mustard_bottle"), double(spec.target_class == "tea_box"),
        geometries[geometry_ids[c]].pregrasp_back, geometries[geometry_ids[c]].yaw_offset,
        std::sqrt(distance_squared), seeds[seed_ids[c]][3], seeds[seed_ids[c]][4], seeds[seed_ids[c]][2]
      };
      scores.push_back(ranker ? ranker->score(vector) : 0.);
      ranking.push_back({{"candidate_id",c},{"geometry_id",geometry_ids[c]},{"seed_id",seed_ids[c]},{"features",vector},
        {"score",ranker ? nlohmann::json(scores.back()) : nlohmann::json(nullptr)}});
    }
    if (ranker) {
      std::stable_sort(candidate_order.begin(), candidate_order.end(),
        [&scores](size_t a, size_t b) {return scores[a] > scores[b];});
    }
    const char * model_sha = std::getenv("MIE1075_GRASP_RANKER_SHA256");
    report["ranking"] = {{"schema","r2_connected_geometry_v1"},
      {"source",ranker ? "learned_branch_order" : "canonical_geometry_order"},
      {"model",path ? path : ""},{"model_sha256",model_sha ? model_sha : ""},{"ordered_features",features},
      {"candidates",ranking},{"planned_order",candidate_order},{"candidate_budget",seeds.size()},
      {"elapsed_ms",std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-started).count()}};
    const char * run_id=std::getenv("MIE1075_RUN_ID");
    const char * scenario_id=std::getenv("MIE1075_SCENARIO_ID");
    const char * trial_seed=std::getenv("MIE1075_TRIAL_SEED");
    report["run_id"]=run_id ? run_id : "";
    report["scenario_id"]=scenario_id ? scenario_id : "";
    report["trial_seed"]=trial_seed ? trial_seed : "";
    report["tool_link"]="ur5e_tool0";
    report["approach_frame"]=target.header.frame_id;
    report["approach_direction"]={std::cos(yaw),std::sin(yaw),0.};
    report["pregrasp_tool_setback_m"]=top ? (jar ? .08 : .04) : .20;
    report["grasp_tool_setback_m"]=top ? 0. : .055;
    report["commanded_closing_aperture_m"]=.01+2.*node_->get_parameter("kitchen_closing_position").as_double();
    save();
  }
  const auto env_enabled=[](const char *key){
    const char *value=std::getenv(key);
    return value&&std::string(value)=="1";
  };
  const bool check_all=offline || (!base_goal && env_enabled("MIE1075_R2_LABEL_ALL"));
  const bool lift_with_payload=env_enabled("MIE1075_R2_VIRTUAL_LIFT_IK");
  report["lift_continuation_scene"]=lift_with_payload?"virtual_attachment":"supported_world_object";
  if(check_all&&(env_enabled("MIE1075_R2_EXPLORE")||env_enabled("MIE1075_R2_EXPLORE_GRASP_ONLY"))){
    const char *trial=std::getenv("MIE1075_TRIAL_SEED");
    if(trial&&*trial)std::rotate(candidate_order.begin(),candidate_order.begin()+std::stoull(trial)%candidate_order.size(),candidate_order.end());
    report["ranking"]["source"]="training_seeded_rotation";
  }
  report["ranking"]["checked_order"]=candidate_order;
  report["exhaustive_label_collection"]=check_all;
  auto text=[](const std::vector<double> &q){std::ostringstream s;s<<std::setprecision(17);for(size_t i=0;i<q.size();++i){if(i)s<<';';s<<q[i];}return s.str();};
  planning_pipeline::PlanningPipeline local_pipeline(model,node_,"pilz_industrial_motion_planner");
  std::unique_ptr<planning_pipeline::PlanningPipeline> offline_ompl;
  // Preserve the original pool and its order. New trajectory geometry is
  // attempted only after the original pool is exhausted. It is deliberately
  // outside the frozen ranker's feature semantics.
  struct Trial {
    size_t slot;
    size_t source;
    double retreat;
    double yaw_delta=0.;
    double tool_roll=0.;
    double height_delta=0.;
    double setback_delta=0.;
    double first_clearance_override=0.;
  };
  std::vector<Trial> trials;
  if(offline)std::sort(candidate_order.begin(),candidate_order.end());
  for(size_t id:candidate_order)trials.push_back({id,id,0.});
  const bool try_retreat=env_enabled("MIE1075_R4_TWO_STAGE_LIFT") && !top &&
    require_transport && (spec.target_class=="mustard_bottle" || spec.target_class=="tea_box" ||
      (jar && (offline || env_enabled("MIE1075_R5_SALT_RETREAT"))));
  if(try_retreat){
    for(double retreat:jar?std::array<double,2>{.020,.040}:std::array<double,2>{.025,.045}){
      for(size_t id:{size_t{0},size_t{5},size_t{7}})trials.push_back({trials.size(),id,retreat});
    }
  }
  // Exposed replay only. These additional azimuths cannot affect live
  // motion or the existing training cohort without a later gated change.
  if(offline && jar && !top && require_transport && env_enabled("MIE1075_R5_REPLAY_SALT_AZIMUTH")){
    for(double yaw_delta:{-.30,-.18,.18,.30}){
      for(size_t id:{size_t{0},size_t{5}}){
        for(double retreat:{.020,.040})trials.push_back({trials.size(),id,retreat,yaw_delta});
      }
    }
  }
  if(offline && tea_faces && require_transport && env_enabled("MIE1075_R8_TEA_BRANCH_PROBE")){
    // 180-degree rotation about the tool's approach axis swaps the pads
    // while preserving the parallel closing line and physical contact width.
    // Compare a separate 10 mm lower grasp band without reducing lift.
    for(size_t source:{size_t{0},size_t{7}}){
      trials.push_back({trials.size(),source,.025,0.,M_PI,0.});
      trials.push_back({trials.size(),source,.025,0.,0.,-.010});
    }
  }
  if(offline && tea_faces && require_transport && env_enabled("MIE1075_R8_TEA_CLEARANCE_PROBE")){
    // The measured pad spans tool Z [-.030,.090] m. These extra setbacks
    // keep the far face at or before .085 m for the declared tea box.
    for(size_t source:{size_t{0},size_t{7}}){
      const bool narrow=geometry_ids[source]>=2;
      const double setback=narrow?.004:.007;
      const double far_face=.055+setback+(narrow?spec.width:spec.depth)/2.;
      if(far_face>.085)continue;
      trials.push_back({trials.size(),source,.025,0.,0.,.012,0.,0.});
      trials.push_back({trials.size(),source,.045,0.,0.,.005,setback,.025});
    }
  }
  const bool reverse_debug=offline && env_enabled("MIE1075_R5_OFFLINE_REVERSED_ORDER");
  if(reverse_debug)std::reverse(trials.begin(),trials.end());
  report["offline_candidate_order"]=reverse_debug?"reverse_stable_slot":"canonical_stable_slot";
  struct TrialGeometry {
    double yaw;
    bool narrow;
    double contact_width;
    double close;
    double lift;
    double clearance;
  };
  const auto trial_geometry=[&](const Trial &trial){
    const auto id=geometry_ids[trial.source];
    const bool narrow=tea_faces && id>=2;
    const double width=spec.shape=="box" ? (narrow?spec.depth:spec.width) : 2.*spec.radius;
    const double ordinary_close=node_->get_parameter("kitchen_closing_position").as_double() -
      (narrow ? (spec.width-spec.depth)/2. : 0.);
    double close=ordinary_close;
    if(spec.target_class=="tea_box" && narrow &&
       env_enabled("MIE1075_R5_EXPERIMENT_TEA_NARROW_PRELOAD")){
      const double expected_deflection=width-(.01+2.*ordinary_close);
      // Keep a commanded aperture below the observed rigid width. The
      // two-millimetre total cap changes the setpoint, not any acceptance gate.
      close+=std::clamp((expected_deflection-.001)*.5,0.,.001);
    }
    const bool short_mustard=!top && spec.target_class=="mustard_bottle" && id>=2;
    const bool short_tea=narrow && id==2 && env_enabled("MIE1075_R2_TEA_LIFT_125");
    const double lift=short_tea?.125:(top?top_lift:(short_mustard?.130:.150));
    const double clearance=trial.first_clearance_override>0. ?
      trial.first_clearance_override : (jar?.030:.035);
    return TrialGeometry{yaw+geometries[id].yaw_offset+trial.yaw_delta,narrow,width,close,lift,clearance};
  };
  constexpr const char * task_schema="r5_grasp_geometry_v2";
  auto task_names=report["ranking"]["ordered_features"].get<std::vector<std::string>>();
  for(const char *name:{"clearance_m","retreat_m","lift_m","contact_width_m","narrow_face",
                        "base_preview","approach_yaw_rad","payload_height_m","payload_width_m","payload_depth_m",
                        "tool_T_object_qx","tool_T_object_qy","tool_T_object_qz","tool_T_object_qw",
                        "current_joint_limit_margin_rad","seed_joint_limit_margin_rad",
                        "destination_available","destination_forward_m","destination_left_m",
                        "destination_height_m","destination_yaw_rad"})task_names.emplace_back(name);
  const auto bounded_margin=[&](const std::vector<double> & positions){
    double margin=std::numeric_limits<double>::infinity();
    for(size_t i=0;i<positions.size();++i){
      const auto & bound=model->getVariableBounds(names[i]);
      if(bound.position_bounded_)
        margin=std::min(margin,std::min(positions[i]-bound.min_position_,bound.max_position_-positions[i]));
    }
    return std::isfinite(margin)?margin:0.;
  };
  const double current_margin=bounded_margin(actual);
  const double width=spec.shape=="box"?spec.width:2.*spec.radius;
  const double depth=spec.shape=="box"?spec.depth:2.*spec.radius;
  geometry_msgs::msg::PoseStamped declared_feature_target;
  const auto feature_dock=node_->get_parameter_or<std::vector<double>>("continuous_dock_pose",{});
  const bool destination_available=feature_dock.size()==3 &&
    config().blackboard->get("place_pose",declared_feature_target) && declared_feature_target.header.frame_id=="map";
  Eigen::Vector3d destination_relative=Eigen::Vector3d::Zero();
  double destination_yaw=0.;
  if(destination_available){
    const auto & goal=declared_feature_target.pose;
    const Eigen::Vector3d p(goal.position.x-feature_dock[0],goal.position.y-feature_dock[1],goal.position.z);
    destination_relative=Eigen::AngleAxisd(-feature_dock[2],Eigen::Vector3d::UnitZ())*p;
    const auto & q=goal.orientation;
    destination_yaw=std::remainder(std::atan2(2.*(q.w*q.z+q.x*q.y),1.-2.*(q.y*q.y+q.z*q.z))
                                   -feature_dock[2],2.*M_PI);
  }
  const Eigen::Matrix3d target_rotation=frame.linear() *
    Eigen::Quaterniond(orientation.w,orientation.x,orientation.y,orientation.z).normalized().toRotationMatrix();
  const auto task_features=[&](const Trial & trial,const TrialGeometry & g){
    auto values=report["ranking"]["candidates"][trial.source]["features"].get<std::vector<double>>();
    const auto tcp=pose(top?0.:.055,height,g.yaw);
    Eigen::Quaterniond relative(tcp.linear().transpose()*target_rotation);
    if(relative.w()<0.)relative.coeffs()*=-1.;
    for(double x:{trial.retreat>0.?g.clearance:0.,trial.retreat,g.lift,g.contact_width,
                  double(g.narrow),double(base_goal!=nullptr),g.yaw,spec.height,width,depth,
                  relative.x(),relative.y(),relative.z(),relative.w(),current_margin,
                  bounded_margin(seeds[seed_ids[trial.source]]),double(destination_available),
                  destination_relative.x(),destination_relative.y(),destination_relative.z(),
                  destination_yaw})values.push_back(x);
    return values;
  };
  if(offline)report["task_feature_schema"]={{"schema",task_schema},{"ordered_features",task_names}};
  if(!offline && !check_all){
    const char *candidate_model=std::getenv("MIE1075_R7_LIFT_FAMILY_RANKER");
    const bool compact=candidate_model && *candidate_model;
    const char *model_path=compact?candidate_model:std::getenv("MIE1075_R5_TASK_RANKER");
    if(model_path && *model_path){
      const auto started=std::chrono::steady_clock::now();
      const std::string schema=compact?"r7_connected_lift_family_v1":task_schema;
      const auto ordered=compact?std::vector<std::string>(task_names.begin(),task_names.begin()+18):task_names;
      const mie1075::DecisionRanker ranker(model_path,schema,ordered);
      std::vector<double> scores(trials.size());
      nlohmann::json trace=nlohmann::json::array();
      for(const auto &trial:trials){
        const auto g=trial_geometry(trial);
        auto features=task_features(trial,g);
        if(compact)features.resize(18);
        const double score=ranker.score(features);
        scores[trial.slot]=score;
        trace.push_back({{"candidate_id",trial.slot},{"original_candidate_id",trial.source},
                         {"features",features},{"score",score}});
      }
      std::sort(trials.begin(),trials.end(),[&](const Trial &a,const Trial &b){
        return scores[a.slot]==scores[b.slot]?a.slot<b.slot:scores[a.slot]>scores[b.slot];
      });
      const char *sha=std::getenv(compact?"MIE1075_R7_LIFT_FAMILY_RANKER_SHA256":"MIE1075_R5_TASK_RANKER_SHA256");
      report["task_ranking"]={{"schema",schema},{"model_path",model_path},
        {"model_sha256",sha?sha:""},{"ordered_features",ordered},{"candidates",trace},
        {"elapsed_ms",std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-started).count()}};
      for(const auto &trial:trials)report["task_ranking"]["checked_order"].push_back(trial.slot);
    }
  }
  if(env_enabled("MIE1075_R5_EXPERIMENT_TEA_NARROW_PRELOAD"))
    report["experimental_narrow_preload"]="bounded one-millimetre per-jaw setpoint increase";
  report["maximum_candidate_budget"]=trials.size();
  report["offline_enumeration"]=offline;
  for(const auto &trial:trials)report["declared_candidate_slots"].push_back(trial.slot);
  if(base_goal || offline){
    group_->setPlanningTime(1.5);
    group_->setNumPlanningAttempts(1);
  }
  geometry_msgs::msg::PoseStamped destination;
  const auto support_id=node_->get_parameter_or<std::string>("continuous_support_id","");
  const bool tea_destination=spec.target_class=="tea_box" && support_id=="place_table__base_col";
  const bool counter_destination=(spec.target_class=="salt_jar" || spec.target_class=="mustard_bottle") &&
    support_id=="kitchen_east_counter__top";
  const bool preview_placement=env_enabled("MIE1075_R4_PLACE_LOOKAHEAD") && require_transport &&
    (tea_destination || (counter_destination &&
      ((offline && env_enabled("MIE1075_R5_OFFLINE_COMPLETE_PLACE")) ||
       (salt_replan && base_goal && jar))));
  const auto placement_planner=tea_destination?"PTP":node_->get_parameter_or<std::string>("continuous_place_planner","");
  report["prospective_placement_required"]=preview_placement;
  if(preview_placement && (target.header.frame_id!="map" ||
     !config().blackboard->get("place_pose",destination) || destination.header.frame_id!="map"))return false;
  const auto declared_dock=node_->get_parameter_or<std::vector<double>>("continuous_dock_pose",{});
  std::shared_ptr<ArmExecutionChannel> pickup_plan_channel;
  if(!base_goal && !offline)
    (void)config().blackboard->get("pickup_plan_channel",pickup_plan_channel);
  report["owned_pickup_plan_channel"]=bool(pickup_plan_channel);
  const auto live_plan=[&](moveit::planning_interface::MoveGroupInterface::Plan & plan){
    if(!pickup_plan_channel)return group_->plan(plan);
    moveit_msgs::msg::MotionPlanRequest request;
    group_->constructMotionPlanRequest(request);
    return pickup_plan_channel->planOnly(request,pickup_plan_halt_,plan);
  };
  unsigned placement_previews=0;
  std::optional<std::chrono::steady_clock::time_point> placement_deadline;
  auto preview_place=[&](const moveit::core::RobotState &carry,
                         const moveit_msgs::msg::AttachedCollisionObject &held,
                         double close,double contact_width,nlohmann::json &trace){
    if(offline || !placement_deadline)placement_deadline=std::min(
      offline_candidate_deadline,std::chrono::steady_clock::now()+std::chrono::seconds(12));
    const auto started=std::chrono::steady_clock::now();
    if(declared_dock.size()!=3 || (!offline && placement_previews>=2) || started>=*placement_deadline){
      trace["outcome"]="preview_budget_or_destination_unavailable";
      return false;
    }
    ++placement_previews;
    planning_scene::PlanningScene future(model);
    future.setPlanningSceneMsg(msg);
    future.setPlanningSceneDiffMsg(diff);
    Eigen::Isometry3d map_T_delivery=Eigen::Isometry3d::Identity();
    map_T_delivery.translation()=Eigen::Vector3d(declared_dock[0],declared_dock[1],0.);
    map_T_delivery.linear()=Eigen::AngleAxisd(declared_dock[2],Eigen::Vector3d::UnitZ()).toRotationMatrix();
    const Eigen::Isometry3d delivery_T_map=map_T_delivery.inverse();
    const Eigen::Isometry3d rigid_change=delivery_T_map*frame.inverse();
    if(!msg.world.octomap.octomap.data.empty())return false;
    for(const auto &id:future.getWorld()->getObjectIds()){
      if(!future.getWorldNonConst()->moveObject(id,rigid_change))return false;
    }
    auto transforms=future.getTransforms().getAllTransforms();
    for(auto &[name,transform]:transforms){
      if(name!=future.getPlanningFrame())transform=rigid_change*transform;
    }
    future.getTransformsNonConst().setAllTransforms(transforms);
    auto state=carry;
    state.setVariablePosition("finger_left_joint",close);
    state.setVariablePosition("finger_right_joint",close);
    state.update();
    future.setCurrentState(state);
    if(!future.processAttachedCollisionObjectMsg(held))return false;
    geometry_msgs::msg::PoseStamped local=destination;
    local.header.frame_id=future.getPlanningFrame();
    const auto &p=destination.pose.position;
    const auto &q=destination.pose.orientation;
    const auto xyz=delivery_T_map*Eigen::Vector3d(p.x,p.y,p.z);
    const Eigen::Quaterniond rotation(delivery_T_map.linear()*Eigen::Quaterniond(q.w,q.x,q.y,q.z).normalized().toRotationMatrix());
    local.pose.position.x=xyz.x();local.pose.position.y=xyz.y();local.pose.position.z=xyz.z();
    local.pose.orientation.x=rotation.x();local.pose.orientation.y=rotation.y();
    local.pose.orientation.z=rotation.z();local.pose.orientation.w=rotation.w();
    moveit_msgs::msg::PlanningScene snapshot;
    future.getPlanningSceneMsg(snapshot);
    trace["predicted_base_map_pose"]=declared_dock;
    trace["object_goal_delivery_xyz_m"]={xyz.x(),xyz.y(),xyz.z()};
    trace["object_goal_delivery_xyzw"]={rotation.x(),rotation.y(),rotation.z(),rotation.w()};
    trace["assumption"]="nominal declared delivery base with frozen prior occupancy, predicted grasp transform";
    trace["transfer_planner"]=placement_planner;
    bool search_exhausted=false;
    const bool passes=checkFuturePlacement(node_,group_,snapshot,local,placement_planner,contact_width,*placement_deadline,
      search_exhausted);
    trace["wall_s"]=std::chrono::duration<double>(std::chrono::steady_clock::now()-started).count();
    trace["outcome"]=passes?"planned":(search_exhausted?"infeasible":"rejected_or_deadline");
    return passes;
  };
  for(const auto &trial:trials){
   if(pickup_plan_channel && pickup_plan_halt_.load())break;
   const auto candidate_started=std::chrono::steady_clock::now();
   if(offline)offline_candidate_deadline=std::min(preview_deadline,candidate_started+std::chrono::seconds(22));
   if((base_goal || offline) && std::chrono::steady_clock::now()>=preview_deadline){
     report["base_preview_outcome"]="planning_budget_exhausted";
     break;
   }
   if(!offline && preview_placement && (placement_previews>=2 ||
      (placement_deadline && std::chrono::steady_clock::now()>=*placement_deadline)))break;
   const size_t ci=trial.source, evidence_id=trial.slot;
   const bool uses_via=trial.retreat>0.;
   if(!offline && uses_via && report["passed"].get<bool>())break;
   const auto geometry=geometries[geometry_ids[ci]];
   const auto [candidate_yaw,narrow_face,contact_width,close,requested_lift_m,clearance]=trial_geometry(trial);
   const auto trial_pose=[&](double back,double up){
     Eigen::Isometry3d result=pose(back,up+trial.height_delta,candidate_yaw);
     if(trial.tool_roll!=0.)result.rotate(Eigen::AngleAxisd(trial.tool_roll,Eigen::Vector3d::UnitZ()));
     return result;
   };
   const auto grasp_pose=trial_pose(top?0.:.055+trial.setback_delta,height);
   const auto pre_pose=trial_pose(geometry.pregrasp_back,height+(top?(jar?.22:.16):0.));
   const auto via_pose=trial_pose(.055+trial.setback_delta,height+clearance);
   const auto lift_pose=trial_pose(top?0.:.055+trial.setback_delta+trial.retreat,height+requested_lift_m);
   nlohmann::json row={{"candidate_id",evidence_id},{"original_candidate_id",ci},
     {"lift_geometry",uses_via?"vertical_clearance_then_retreat":"vertical"},
     {"azimuth_delta_rad",trial.yaw_delta},
     {"initial_vertical_clearance_m",uses_via?clearance:0.},{"lift_retreat_m",trial.retreat},{"seed",ci},{"seed_id",seed_ids[ci]},{"geometry_id",geometry_ids[ci]},
     {"pregrasp_back_m",geometry.pregrasp_back},{"approach_yaw",candidate_yaw},
     {"requested_initial_lift_m",requested_lift_m},{"tea_narrow_face",narrow_face},
     {"expected_contact_width_m",contact_width},{"closing_position_m",close}};
   if(trial.tool_roll!=0. || trial.height_delta!=0. || trial.setback_delta!=0. ||
      trial.first_clearance_override!=0.){
     row["grasp_setback_delta_m"]=trial.setback_delta;
     row["tool_roll_rad"]=trial.tool_roll;
     row["grasp_height_delta_m"]=trial.height_delta;
     row["snapshot_experiment"]=true;
   }else if(offline){
     row["task_features"]=task_features(trial,trial_geometry(trial));
   }
   const auto finish_row=[&](){
     if(candidate_expired() && !row.value("passed",false)){
       row["censored"]=true;
       row["failure"]="offline candidate deadline";
     }
     if(offline)row["candidate_budget_s"]=22;
     row["elapsed_s"]=std::chrono::duration<double>(std::chrono::steady_clock::now()-candidate_started).count();
     report["candidates"].push_back(row);
   };
   auto grasp=*current;
   grasp.setJointGroupPositions(jmg,seeds[seed_ids[ci]]);
   size_t grasp_bounds_rejects=0,grasp_collision_rejects=0,grasp_returned_states=0;
   const auto grasp_valid=[&](moveit::core::RobotState *state,
     const moveit::core::JointModelGroup *group,const double *positions) {
     ++grasp_returned_states;
     state->setJointGroupPositions(group,positions);
     state->update();
     if(!state->satisfiesBounds(group)){
       ++grasp_bounds_rejects;
       return false;
     }
     if(scene.isStateColliding(*state)){
       ++grasp_collision_rejects;
       if(grasp_collision_rejects==1){
         // A bounded diagnostic on the first rejected state. Keep the
         // same authoritative scene and leave the gate's result unchanged.
         collision_detection::CollisionRequest request;
         request.contacts=true;
         request.max_contacts=12;
         collision_detection::CollisionResult collisions;
         scene.checkCollision(request,collisions,*state);
         std::vector<double> rejected;
         state->copyJointGroupPositions(group,rejected);
         const auto &fk=state->getGlobalLinkTransform("ur5e_tool0");
         auto & witness=row["grasp_ik_first_collision"];
         witness={{"joint_positions_rad",rejected},
           {"fk_translation_error_m",(fk.translation()-grasp_pose.translation()).norm()},
           {"fk_orientation_error_rad",Eigen::AngleAxisd(
             grasp_pose.linear().transpose()*fk.linear()).angle()},
           {"collision_pairs",nlohmann::json::array()},
           {"stage","native initial grasp IK state before trajectory"}};
         for(const auto &pair:collisions.contacts){
           for(const auto &contact:pair.second){
             witness["collision_pairs"].push_back({{"body1",pair.first.first},
               {"body2",pair.first.second},{"depth_m",contact.depth}});
           }
         }
       }
       return false;
     }
     return true;
   };
   const bool grasp_passed=grasp.setFromIK(jmg,grasp_pose,"ur5e_tool0",.15,grasp_valid);
   row["grasp_ik_gate_counts"]={{"solver_callback_states",grasp_returned_states},
     {"bounds_rejected",grasp_bounds_rejects},{"collision_rejected",grasp_collision_rejects}};
   if(!grasp_passed){row["failure"]="grasp IK";finish_row();save();continue;}
   auto pre=grasp;
   if(!pre.setFromIK(jmg,pre_pose,"ur5e_tool0",.15,valid)){row["failure"]="pregrasp IK";finish_row();save();continue;}
   represent_near(pre,*current);
   grasp=pre;
   if(!continue_ik(grasp,grasp_pose,scene,row["continuation_diagnostic"])){row["failure"]="approach IK continuation";finish_row();save();continue;}
   auto lifted=grasp, via=grasp;
   bool lift_found=false;
   if(lift_with_payload||uses_via){
     planning_scene::PlanningScene lift_scene(model);
     lift_scene.setPlanningSceneMsg(msg);
     lift_scene.setPlanningSceneDiffMsg(diff);
     lift_scene.setCurrentState(grasp);
     if(lift_scene.processAttachedCollisionObjectMsg(held_at(grasp))){
       auto attached=lift_scene.getCurrentState();
       if(uses_via){
         lift_found=continue_ik(attached,via_pose,lift_scene,row["vertical_clearance_diagnostic"]);
         via=attached;
         if(lift_found)lift_found=continue_ik(attached,lift_pose,lift_scene,row["continuation_diagnostic"]);
         else row["failed_lift_phase"]="first_vertical_clearance";
       }else{
         lift_found=continue_ik(attached,lift_pose,lift_scene,row["continuation_diagnostic"]);
       }
       if(lift_found){
         std::vector<double> solution;
         attached.copyJointGroupPositions(jmg,solution);
         lifted.setJointGroupPositions(jmg,solution);
         lifted.update();
       }
     }else{
       row["continuation_diagnostic"]={{"reason","virtual payload attachment rejected before lift IK"}};
     }
   }else{
     lift_found=continue_ik(lifted,lift_pose,scene,row["continuation_diagnostic"]);
   }
   if(!lift_found){row["failure"]="lift IK continuation";finish_row();save();continue;}
   std::vector<double> pre_q,grasp_q,lift_q,transport_q;pre.copyJointGroupPositions(jmg,pre_q);grasp.copyJointGroupPositions(jmg,grasp_q);lifted.copyJointGroupPositions(jmg,lift_q);auto transport=lifted;
   auto fixed=node_->get_parameter("kitchen_transport_joints").as_double_array();if(fixed.size()==6)transport.setJointGroupPositions(jmg,fixed);else if(top){if(require_transport){Eigen::Isometry3d carry=current->getGlobalLinkTransform("base_link");carry.translation()+=carry.linear()*Eigen::Vector3d(.25,.05,.95);carry.linear()=(Eigen::AngleAxisd(M_PI,Eigen::Vector3d::UnitX())).toRotationMatrix();if(!transport.setFromIK(jmg,carry,"ur5e_tool0",.15,valid)){row["failure"]="top transport IK";finish_row();save();continue;}}}
   else transport.setToDefaultValues(jmg,"stage3_transport");transport.copyJointGroupPositions(jmg,transport_q);
   for(const auto &[stage,state,desired]:
       std::array<std::tuple<const char *,const moveit::core::RobotState *,const Eigen::Isometry3d *>,3>{{
         {"pregrasp",&pre,&pre_pose},{"grasp",&grasp,&grasp_pose},{"lift",&lifted,&lift_pose}
       }}){
     const auto &fk=state->getGlobalLinkTransform("ur5e_tool0");
     row["fk_errors"][stage]={{"translation_m",(fk.translation()-desired->translation()).norm()},
       {"orientation_rad",Eigen::AngleAxisd(desired->linear().transpose()*fk.linear()).angle()}};
   }
   std::vector<double> via_q;
   if(uses_via){
     via.copyJointGroupPositions(jmg,via_q);
     row["lift_via"]=via_q;
   }
   row["pregrasp"]=pre_q;row["grasp"]=grasp_q;row["lift"]=lift_q;row["transport"]=transport_q;
   auto preceding=*current;moveit_msgs::msg::AttachedCollisionObject held;bool safe=true;std::vector<std::vector<double>> goals={pre_q,grasp_q,lift_q,transport_q};
   if(uses_via)goals.insert(goals.begin()+2,via_q);
   const size_t carry_step=uses_via?4:3;
   moveit_msgs::msg::RobotTrajectory certified_approach;
   for(size_t step=0;step<(require_transport?goals.size():size_t(3));++step){
    planning_scene::PlanningScene check(model);check.setPlanningSceneMsg(msg);check.setPlanningSceneDiffMsg(diff);check.setCurrentState(preceding);
    moveit_msgs::msg::RobotState start;moveit::core::robotStateToRobotStateMsg(preceding,start);
    if(step>=2){
     if(step==2){
      held=held_at(preceding);
      const auto &pose=held.object.primitive_poses.front();
      const auto &location=pose.position;
      const auto &rotation=pose.orientation;
      row["initial_object_to_tool_xyz"]={location.x,location.y,location.z};
      row["predicted_tool_T_object"]={
        {"xyz_m",{location.x,location.y,location.z}},
        {"xyzw",{rotation.x,rotation.y,rotation.z,rotation.w}},
        {"attached_link",held.link_name},{"payload_id",held.object.id},
        {"touch_links",held.touch_links},{"primitive_dimensions_m",shape.dimensions},
        {"primitive_type",shape.type},
        {"source","sensor pose and grasp IK; not a physical attachment measurement"}
      };
     }
     start.attached_collision_objects={held};
     check.processAttachedCollisionObjectMsg(held);
    }
    if(step==2){
     collision_detection::CollisionRequest q;q.contacts=true;q.max_contacts=20;collision_detection::CollisionResult r;check.checkCollision(q,r,check.getCurrentState());
     bool expected_only=true;for(auto &pair:r.contacts)for(auto &contact:pair.second){row["lift_start_contacts"].push_back({{"body1",pair.first.first},{"body2",pair.first.second},{"depth",contact.depth}});bool support=(pair.first.first==payloadId(node_)&&pair.first.second=="pick_table__col")||(pair.first.second==payloadId(node_)&&pair.first.first=="pick_table__col");if(!support||contact.depth>1e-6)expected_only=false;}
     if(!expected_only){row["failure"]="unexpected lift start penetration";safe=false;break;}
     check.getAllowedCollisionMatrixNonConst().setEntry(payloadId(node_),"pick_table__col",true);
    }
    std::vector<double> predecessor_joints;preceding.copyJointGroupPositions(jmg,predecessor_joints);
    const auto requested_planner=step>=1&&step<carry_step?"LIN":
      (step==carry_step?node_->get_parameter("kitchen_transport_planner").as_string():"PTP");
    group_->setStartState(start);group_->setPlanningPipelineId("pilz_industrial_motion_planner");group_->setPlannerId(requested_planner);group_->setMaxVelocityScalingFactor(step==1?.15:.10);group_->setMaxAccelerationScalingFactor(step==1?.15:.10);group_->setJointValueTarget(goals[step]);moveit::planning_interface::MoveGroupInterface::Plan plan;
    auto plan_only=[&](bool ompl=false){
     if(step<2 && !base_goal && !offline)return live_plan(plan);
     // A local immutable planning snapshot represents the FUTURE attachment.
     // It does not remove the observed object from the live, ungrasped world.
     moveit_msgs::msg::MotionPlanRequest request;group_->constructMotionPlanRequest(request);request.start_state=start;
     if(offline){
       request.allowed_planning_time=std::min(request.allowed_planning_time,
         std::chrono::duration<double>(offline_candidate_deadline-std::chrono::steady_clock::now()).count());
       if(request.allowed_planning_time<=0.)
         return moveit::core::MoveItErrorCode(moveit_msgs::msg::MoveItErrorCodes::TIMED_OUT);
     }
     planning_interface::MotionPlanResponse response;auto snapshot=std::make_shared<planning_scene::PlanningScene>(model);moveit_msgs::msg::PlanningScene virtual_message;check.getPlanningSceneMsg(virtual_message);snapshot->setPlanningSceneMsg(virtual_message);std::ofstream(prefix.string()+"_c"+std::to_string(evidence_id)+"_virtual_s"+std::to_string(step)+".yaml")<<rosidl_generator_traits::to_yaml(virtual_message);
     auto &pipeline=ompl?*offline_ompl:local_pipeline;
     if(!pipeline.generatePlan(snapshot,request,response))return response.error_code;
     if(!response.trajectory)return moveit::core::MoveItErrorCode(moveit_msgs::msg::MoveItErrorCodes::INVALID_MOTION_PLAN);
     response.trajectory->getRobotTrajectoryMsg(plan.trajectory);plan.start_state=response.start_state;return response.error_code;
    };auto code=plan_only();
    std::string pipeline="pilz_industrial_motion_planner";
    if(code!=moveit::core::MoveItErrorCode::SUCCESS&&step==0&&!base_goal){
      group_->setPlanningPipelineId("ompl");group_->setPlannerId("");pipeline="ompl";
      if(offline){
        if(!offline_ompl)offline_ompl=std::make_unique<planning_pipeline::PlanningPipeline>(model,node_,"ompl");
        code=plan_only(true);
      }else{
        code=live_plan(plan);
      }
    }
    nlohmann::json segment={{"step",step},{"code",code.val},{"error_message",code.message},{"error_source",code.source},{"pipeline",pipeline},{"planner",pipeline=="ompl"?"":requested_planner},{"start_joints",predecessor_joints},{"goal_joints",goals[step]},{"trajectory_points",plan.trajectory.joint_trajectory.points.size()},{"samples",0}};
    if(code!=moveit::core::MoveItErrorCode::SUCCESS||plan.trajectory.joint_trajectory.points.size()<2){
      segment["failure"]=code==moveit::core::MoveItErrorCode::SUCCESS?
        "planner returned fewer than two points":"planner response failure";
      segment["before_trajectory_generated"]=plan.trajectory.joint_trajectory.points.empty();
      row["failure"]=segment["failure"];
      row["segments"].push_back(segment);safe=false;break;
    }
    auto &jt=plan.trajectory.joint_trajectory;
    auto reject_segment=[&](const char *reason){
      segment["failure"]=reason;row["failure"]=reason;row["segments"].push_back(segment);safe=false;
    };
    if(jt.joint_names!=names){reject_segment("joint ordering");break;}
    for(size_t i=0;i<jt.points.size();++i){
      const auto &p=jt.points[i];
      if(p.positions.size()!=6||p.velocities.size()!=6||p.accelerations.size()!=6){
        segment["invalid_point"]=i;reject_segment("missing PVA fields");break;
      }
      if(i&&rclcpp::Duration(p.time_from_start)<=rclcpp::Duration(jt.points[i-1].time_from_start)){
        segment["invalid_point"]=i;reject_segment("nonincreasing trajectory time");break;
      }
    }
    if(!safe)break;
    for(size_t j=0;j<goals[step].size();++j){
      if(std::abs(jt.points.back().positions[j]-goals[step][j])>.001){
        segment["invalid_joint"]=names[j];segment["actual_endpoint"]=jt.points.back().positions;
        reject_segment("endpoint branch mismatch");break;
      }
    }
    if(!safe)break;
    std::ofstream(prefix.string()+"_c"+std::to_string(evidence_id)+"_s"+std::to_string(step)+".yaml")<<rosidl_generator_traits::to_yaml(plan.trajectory);size_t samples=0;auto state=check.getCurrentState();joint_trajectory_controller::Trajectory native;
    for(size_t i=1;safe&&i<jt.points.size();++i){auto &a=jt.points[i-1];auto &b=jt.points[i];double ta=rclcpp::Duration(a.time_from_start).seconds(),tb=rclcpp::Duration(b.time_from_start).seconds(),delta=0.;for(size_t j=0;j<a.positions.size();++j)delta=std::max(delta,std::abs(b.positions[j]-a.positions[j]));int count=std::max({1,int(std::ceil((tb-ta)/.005)),int(std::ceil(delta/.01))});
     for(int k=0;safe&&k<=count;++k){
     if(candidate_expired()){safe=false;segment["failure"]="offline candidate deadline";break;}
     trajectory_msgs::msg::JointTrajectoryPoint p;native.interpolate_between_points(rclcpp::Time(int64_t(ta*1e9),RCL_ROS_TIME),a,rclcpp::Time(int64_t(tb*1e9),RCL_ROS_TIME),b,rclcpp::Time(int64_t((ta+(tb-ta)*k/count)*1e9),RCL_ROS_TIME),p);++samples;
     for(size_t j=0;j<6;++j){auto bounds=model->getVariableBounds(jt.joint_names[j]);if(!std::isfinite(p.positions[j])||!std::isfinite(p.velocities[j])||!std::isfinite(p.accelerations[j])||(bounds.velocity_bounded_&&std::abs(p.velocities[j])>bounds.max_velocity_+1e-7)||(bounds.acceleration_bounded_&&std::abs(p.accelerations[j])>bounds.max_acceleration_+1e-7)){safe=false;segment["failure"]="native interpolation limits";segment["invalid_joint"]=jt.joint_names[j];segment["invalid_sample_time_s"]=ta+(tb-ta)*k/count;segment["invalid_pva"]={p.positions[j],p.velocities[j],p.accelerations[j]};segment["dynamic_limit_max"]={bounds.max_velocity_,bounds.max_acceleration_};row["failure"]=segment["failure"];break;}}
     if(!safe)break;state.setVariablePositions(jt.joint_names,p.positions);state.update();collision_detection::CollisionRequest request;request.contacts=true;request.max_contacts=10;collision_detection::CollisionResult result;check.checkCollision(request,result,state);
     if(step==2){auto strict=check.getAllowedCollisionMatrix();strict.setEntry(payloadId(node_),"pick_table__col",false);collision_detection::CollisionResult support_result;check.checkCollision(request,support_result,state,strict);for(auto &pair:support_result.contacts)for(auto &contact:pair.second)if(contact.depth>1e-6){result.collision=true;result.contacts[pair.first].push_back(contact);}}
     const bool bounded=state.satisfiesBounds();
     if(!bounded||result.collision){
       safe=false;
       segment["failure"]=bounded?"sampled scene collision":"sampled position outside hard limit";
       row["failure"]=segment["failure"];
       segment["invalid_point"]=i;
       segment["invalid_sample_time_s"]=ta+(tb-ta)*k/count;
       segment["invalid_joint_positions"]=p.positions;
       if(!bounded){
         for(size_t joint=0;joint<jt.joint_names.size();++joint){
           const auto &name=jt.joint_names[joint];
           const auto &limit=model->getVariableBounds(name);
           if(limit.position_bounded_&&(p.positions[joint]<limit.min_position_||p.positions[joint]>limit.max_position_)){
             segment["invalid_joint"]=name;
             segment["position_bounds_rad"]={limit.min_position_,limit.max_position_};
             break;
           }
         }
       }
       for(auto &pair:result.contacts)for(auto &contact:pair.second)
         segment["contacts"].push_back({{"body1",pair.first.first},{"body2",pair.first.second},
           {"depth",contact.depth},{"position",{contact.pos.x(),contact.pos.y(),contact.pos.z()}}});
     }}
    }
    if(safe && step==1 && jar && uses_via && !base_goal && !offline)
      certified_approach=plan.trajectory;
    segment["samples"]=samples;row["segments"].push_back(segment);preceding.setVariablePositions(jt.joint_names,jt.points.back().positions);preceding.update();if(!safe)break;
   }
   if(safe && preview_placement){
     row["pickup_carry_passed"]=true;
     safe=preview_place(preceding,held,close,contact_width,row["prospective_placement"]);
     if(!safe)row["failure"]="prospective complete placement unavailable";
   }
   row["elapsed_s"]=std::chrono::duration<double>(std::chrono::steady_clock::now()-candidate_started).count();
   row["passed"]=safe;
   if(offline && row.contains("prospective_placement") && !safe &&
      row["prospective_placement"].value("outcome","")!="infeasible")
     row["censored"]=true;
   finish_row();
   if(safe&&!report["passed"].get<bool>()){
     joints_={text(pre_q),text(grasp_q),text(lift_q),text(transport_q)};
     report["passed"]=true;
     lift_via_joints_=uses_via?text(via_q):"";
     checked_grasp_trajectory_=std::move(certified_approach);
     report["selected_candidate_id"]=evidence_id;
     if (salt_replan && !base_goal && !offline) {
       moveit_msgs::msg::PlanningScene validated_scene;
       scene.getPlanningSceneMsg(validated_scene);
       const auto revision = graspSceneRevision(validated_scene);
       config().blackboard->set("r7_validated_grasp_scene",revision);
       report["selected_scene_revision"]=revision;
     }
     report["selected_lift_geometry"]=uses_via?"vertical_clearance_then_retreat":"vertical";
     report["selected_geometry_id"]=geometry_ids[ci];
     report["selected_seed_id"]=seed_ids[ci];
     report["selected_tea_narrow_face"]=narrow_face;
     report["selected_contact_width_m"]=contact_width;
     report["commanded_closing_aperture_m"]=.01+2.*close;
     selected_contact_width_=contact_width;
     selected_closing_position_=close;
   }
   save();
   if(safe&&!check_all)break;
  }
  group_->setStartStateToCurrentState();save();return report["passed"].get<bool>();
  };
  if(!preview_only_)return plan_at(nullptr,-1);
  bool any_base=false;
  for(size_t i=0;i<bases.size()&&std::chrono::steady_clock::now()<preview_deadline;++i){
    if(plan_at(&bases[i],base_ids[i])){
      if(!any_base)chosen_preview_=bases[i];
      any_base=true;
      if(!offline)return true;
    }
  }
  return any_base;
 });return BT::NodeStatus::RUNNING;}
BT::NodeStatus PlanKitchenGrasp::onRunning(){if(future_.wait_for(std::chrono::seconds(0))!=std::future_status::ready)return BT::NodeStatus::RUNNING;try{if(future_.get()){
 if(preview_only_){setOutput("chosen_base",chosen_preview_);return BT::NodeStatus::SUCCESS;}
 if(node_->has_parameter("kitchen_grasp_contact_width")){
  const auto updated=node_->set_parameter(rclcpp::Parameter("kitchen_grasp_contact_width",selected_contact_width_));
  if(!updated.successful)throw std::runtime_error(updated.reason);
  config().blackboard->set("kitchen_closing_position",selected_closing_position_);
 }
 if(config().output_ports.count("grasp_trajectory"))
  setOutput("grasp_trajectory",checked_grasp_trajectory_);
 setOutput("lift_via_required",!lift_via_joints_.empty());
 setOutput("lift_via_joints",lift_via_joints_);
 for(size_t i=0;i<4;++i)setOutput(std::vector<std::string>{"pregrasp_joints","grasp_joints","lift_joints","transport_joints"}[i],joints_[i]);return BT::NodeStatus::SUCCESS;}}catch(const UnconfirmedGraspScene &error){
 reportFailure(config().blackboard,error.what(),4);
 // An unknown scene can invalidate the fallback redocking motion.
 // The engine catches this and terminates the subtask before fallback.
 throw;
 }catch(const std::exception &e){RCLCPP_ERROR(node_->get_logger(),"Kitchen connected preflight: %s",e.what());}reportFailure(config().blackboard,"No connected short-object grasp/lift/transport path",4);return BT::NodeStatus::FAILURE;}
void PlanKitchenGrasp::onHalted(){pickup_plan_halt_.store(true);if(future_.valid())future_.wait();}
}
