#pragma once
#include "pick_place_orchestrator/evidence_paths.hpp"
#include "pick_place_orchestrator/kitchen_payload.hpp"
#include "pick_place_orchestrator/planning_scene_reader.hpp"
#include <joint_trajectory_controller/trajectory.hpp>
#include <moveit/planning_scene/planning_scene.hpp>
#include <moveit_msgs/srv/get_planning_scene.hpp>
#include <nlohmann/json.hpp>
#include <filesystem>
#include <fstream>
#include <chrono>
#include <optional>
namespace pick_place_orchestrator {
inline bool checkNativeQuintic(const rclcpp::Node::SharedPtr &node,const moveit::core::RobotModelConstPtr &model,const moveit_msgs::msg::RobotTrajectory &trajectory,const std::shared_ptr<PlanningSceneReader> &reader,bool linear_pose=false,double radial_padding=0.,double axial_padding=0.,
 const moveit_msgs::msg::PlanningScene *isolated_scene=nullptr){
 if(radial_padding>0. && node->get_parameter_or<bool>("continuous_loaded_profile_required",false) && kitchenPayload(node).target_class=="mustard_bottle") axial_padding=std::max(axial_padding,node->get_parameter_or<double>("continuous_mustard_axial_padding",.005));
 if(!std::isfinite(radial_padding)||!std::isfinite(axial_padding)||radial_padding<0.||radial_padding>.025||axial_padding<0.||axial_padding>.01)return false;const double max_dt=radial_padding>0.?.002:.005,max_step=radial_padding>0.?.005:.01;
 auto snapshot = isolated_scene ? std::optional<moveit_msgs::msg::PlanningScene>(*isolated_scene) :
   readPlanningScene(node, reader, "native_spline_scene_read", 1023, 2);
 if (!snapshot) return false;
 auto msg = std::move(*snapshot);
 for(auto &body:msg.robot_state.attached_collision_objects)if(body.object.id==payloadId(node))for(auto &shape:body.object.primitives)if(shape.type==shape_msgs::msg::SolidPrimitive::CYLINDER){shape.dimensions[0]+=2*axial_padding;shape.dimensions[1]+=radial_padding;}else if(shape.type==shape_msgs::msg::SolidPrimitive::BOX){shape.dimensions[0]+=2*radial_padding;shape.dimensions[1]+=2*radial_padding;shape.dimensions[2]+=2*axial_padding;}planning_scene::PlanningScene scene(model);scene.setPlanningSceneMsg(msg);auto state=scene.getCurrentState();const auto &jt=trajectory.joint_trajectory;
 nlohmann::json report={{"interpolation","installed JTC native PVA quintic"},{"max_dt_s",max_dt},{"max_endpoint_joint_step_rad",max_step},{"payload_radial_padding_m",radial_padding},{"payload_axial_padding_m",axial_padding},{"continuous_collision_proof",false},{"payload_included",state.hasAttachedBody(payloadId(node))},{"samples",0},{"passed",false},{"reason","invalid trajectory"}};bool ok=jt.points.size()>1;size_t samples=0;
 for(const auto &p:jt.points)if(p.positions.size()!=jt.joint_names.size()||p.velocities.size()!=jt.joint_names.size()||p.accelerations.size()!=jt.joint_names.size())ok=false;
 Eigen::Isometry3d line_start=Eigen::Isometry3d::Identity(),line_end=line_start;
 if(ok&&linear_pose){auto a=state,b=state;a.setVariablePositions(jt.joint_names,jt.points.front().positions);b.setVariablePositions(jt.joint_names,jt.points.back().positions);a.update();b.update();line_start=a.getGlobalLinkTransform("ur5e_tool0");line_end=b.getGlobalLinkTransform("ur5e_tool0");}
 report["linear_pose_constraint_checked"]=linear_pose;report["cartesian_line_tolerance_m"]=.005;report["orientation_tolerance_rad"]=.02;
 joint_trajectory_controller::Trajectory native;
 for(size_t i=1;ok&&i<jt.points.size();++i){const auto &a=jt.points[i-1],&b=jt.points[i];double ta=rclcpp::Duration(a.time_from_start).seconds(),tb=rclcpp::Duration(b.time_from_start).seconds();if(!std::isfinite(ta)||!std::isfinite(tb)||tb<=ta){ok=false;break;}double delta=0.;for(size_t j=0;j<a.positions.size();++j)delta=std::max(delta,std::abs(b.positions[j]-a.positions[j]));int count=std::max({1,int(std::ceil((tb-ta)/max_dt)),int(std::ceil(delta/max_step))});
  for(int k=0;k<=count;++k){double t=ta+(tb-ta)*double(k)/count;trajectory_msgs::msg::JointTrajectoryPoint p;native.interpolate_between_points(rclcpp::Time(int64_t(ta*1e9),RCL_ROS_TIME),a,rclcpp::Time(int64_t(tb*1e9),RCL_ROS_TIME),b,rclcpp::Time(int64_t(t*1e9),RCL_ROS_TIME),p);++samples;
   for(size_t j=0;j<jt.joint_names.size();++j){const auto &bounds=model->getVariableBounds(jt.joint_names[j]);if(!std::isfinite(p.positions[j])||!std::isfinite(p.velocities[j])||!std::isfinite(p.accelerations[j])||(bounds.velocity_bounded_&&std::abs(p.velocities[j])>bounds.max_velocity_+1e-7)||(bounds.acceleration_bounded_&&std::abs(p.accelerations[j])>bounds.max_acceleration_+1e-7)){ok=false;report["reason"]="interpolated numeric/velocity/acceleration limit";report["invalid_joint"]=jt.joint_names[j];report["invalid_sample_time_s"]=t;report["invalid_pva"]={p.positions[j],p.velocities[j],p.accelerations[j]};}}
   if(!ok)break;state.setVariablePositions(jt.joint_names,p.positions);state.update();if(!state.satisfiesBounds()){ok=false;report["reason"]="interpolated position bounds";break;}
   if(node->get_parameter_or<bool>("kitchen_require_upright_payload",false)&&state.hasAttachedBody(payloadId(node))){
    const auto &shapes=state.getAttachedBody(payloadId(node))->getGlobalCollisionBodyTransforms();
    if(shapes.empty()||shapes.front().linear()(2,2)<std::cos(5.*M_PI/180.)){ok=false;report["reason"]="optional short-object semantic cap-up constraint";break;}
   }
   if(linear_pose){const auto &tcp=state.getGlobalLinkTransform("ur5e_tool0");Eigen::Vector3d d=line_end.translation()-line_start.translation();double alpha=d.squaredNorm()>1e-12?std::clamp((tcp.translation()-line_start.translation()).dot(d)/d.squaredNorm(),0.,1.):0.;double deviation=(tcp.translation()-line_start.translation()-alpha*d).norm();double angle=Eigen::Quaterniond(tcp.linear()).angularDistance(Eigen::Quaterniond(line_end.linear()));if(deviation>.005||angle>.0200001){ok=false;report["reason"]="interpolated LIN Cartesian constraint";report["line_deviation_m"]=deviation;report["orientation_error_rad"]=angle;break;}}
   collision_detection::CollisionRequest cq;cq.contacts=true;cq.max_contacts=10;collision_detection::CollisionResult cr;scene.checkCollision(cq,cr,state);if(cr.collision){ok=false;report["reason"]="interpolated collision";report["invalid_sample_time_s"]=t;for(const auto &pair:cr.contacts)for(const auto &contact:pair.second)report["contacts"].push_back({pair.first.first,pair.first.second,contact.depth});break;}
  }
 }
 report["scene_scope"]=isolated_scene?"prospective_clone":"authoritative_live";
 report["samples"]=samples;report["passed"]=ok;if(ok)report["reason"]="dense native spline states within limits and collision-free in actual snapshot";
 if(const char *folder=std::getenv("GRASP_EVIDENCE")){auto root=std::filesystem::weakly_canonical(folder);if(!isWorkspaceEvidencePath(root))return false;auto name="native_check_"+std::to_string(std::chrono::steady_clock::now().time_since_epoch().count());std::ofstream(root/(name+".json"))<<report.dump(2);std::ofstream(root/(name+"_scene.yaml"))<<rosidl_generator_traits::to_yaml(msg);std::ofstream(root/(name+"_trajectory.yaml"))<<rosidl_generator_traits::to_yaml(trajectory);}
 RCLCPP_INFO(node->get_logger(),"Native quintic dense check passed=%d samples=%zu attached=%d",int(ok),samples,int(state.hasAttachedBody(payloadId(node))));return ok;
}
}
