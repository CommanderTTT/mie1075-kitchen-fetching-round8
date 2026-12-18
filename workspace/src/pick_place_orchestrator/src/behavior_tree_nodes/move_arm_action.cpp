#include "pick_place_orchestrator/grasp_scene_revision.hpp"
#include <string_view>
#include <cstdlib>
#include "pick_place_orchestrator/native_quintic_check.hpp"
#include "pick_place_orchestrator/behavior_tree_nodes.hpp"
#include "pick_place_orchestrator/arm_execution_channel.hpp"
#include <cmath>
#include <algorithm>
#include <sstream>
#include "moveit_msgs/msg/constraints.hpp"
#include "moveit_msgs/msg/orientation_constraint.hpp"
#include "moveit_msgs/msg/robot_state.hpp"
#include "moveit/robot_state/robot_state.hpp"
#include "moveit/robot_state/conversions.hpp"
#include "moveit/robot_trajectory/robot_trajectory.hpp"
#include "moveit/trajectory_processing/time_optimal_trajectory_generation.hpp"
#include <optional>
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"

namespace pick_place_orchestrator
{

namespace
{
using MoveGroup = moveit::planning_interface::MoveGroupInterface;

std::optional<moveit_msgs::msg::RobotTrajectory> seededReleasedTeaRetreat(
    const rclcpp::Node::SharedPtr & node, MoveGroup & group,
    const std::shared_ptr<PlanningSceneReader> & reader,
    const geometry_msgs::msg::PoseStamped & target, const std::atomic_bool & halt,
    double velocity_scale, double acceleration_scale)
{
  const auto begin_wall=std::chrono::steady_clock::now();
  const auto deadline=begin_wall+std::chrono::seconds(7);
  const auto logger=node->get_logger();
  const auto reject=[&](const char * reason) -> std::optional<moveit_msgs::msg::RobotTrajectory> {
    RCLCPP_WARN(logger,"R5_TEA_RETREAT rejected: %s",reason);
    return std::nullopt;
  };
  const auto unpack=[&](const char * operation) {
    return readPlanningScene(node,reader,operation,1023,1,std::chrono::milliseconds(1200));
  };
  const auto world_confirms_release=[&](const moveit_msgs::msg::PlanningScene & message) {
    const auto id=payloadId(node);
    return message.robot_state.attached_collision_objects.empty() &&
      std::any_of(message.world.collision_objects.begin(),message.world.collision_objects.end(),
                  [&](const auto & object) {return object.id==id && !object.primitives.empty();});
  };
  const auto snapshot=unpack("r5_released_tea_retreat_scene");
  if(!snapshot || !world_confirms_release(*snapshot))return reject("released payload scene unconfirmed");
  const auto measured=group.getCurrentState(.5);
  if(!measured || halt.load())return reject("measured start unavailable or halted");
  const auto model=group.getRobotModel();
  const auto * joints=model->getJointModelGroup("robot_arm");
  if(!joints)return reject("arm group unavailable");
  planning_scene::PlanningScene scene(model);
  scene.setPlanningSceneMsg(*snapshot);
  scene.setCurrentState(*measured);
  auto state=scene.getCurrentState();
  if(!state.satisfiesBounds() || scene.isStateColliding(state,"",false))
    return reject("measured withdrawal start invalid");

  if(!scene.knowsFrameTransform(target.header.frame_id))return reject("withdrawal target frame unavailable");
  auto goal=Eigen::Isometry3d::Identity();
  const auto & p=target.pose.position;
  const auto & q=target.pose.orientation;
  const Eigen::Quaterniond rotation(q.w,q.x,q.y,q.z);
  if(!rotation.coeffs().allFinite() || std::abs(rotation.norm()-1.)>.01)
    return reject("invalid withdrawal orientation");
  goal.translation()=Eigen::Vector3d(p.x,p.y,p.z);
  goal.linear()=rotation.normalized().toRotationMatrix();
  goal=scene.getFrameTransform(target.header.frame_id)*goal;
  const auto first=state.getGlobalLinkTransform("ur5e_tool0");
  const Eigen::Quaterniond from_rotation(first.linear()), to_rotation(goal.linear());
  const double distance=(goal.translation()-first.translation()).norm();
  if(!std::isfinite(distance) || distance<.005 || distance>.35 ||
      from_rotation.angularDistance(to_rotation)>.02)
    return reject("requested retreat outside the checked straight-motion scope");

  robot_trajectory::RobotTrajectory path(model,"robot_arm");
  path.addSuffixWayPoint(state,0.);
  const int steps=static_cast<int>(std::ceil(distance/.005));
  for(int i=1;i<=steps;++i){
    if(halt.load() || std::chrono::steady_clock::now()>=deadline)return reject("planning deadline or halt");
    const double alpha=static_cast<double>(i)/steps;
    auto waypoint=goal;
    waypoint.translation()=first.translation()+(goal.translation()-first.translation())*alpha;
    waypoint.linear()=from_rotation.slerp(alpha,to_rotation).toRotationMatrix();
    std::vector<double> predecessor;
    state.copyJointGroupPositions(joints,predecessor);
    const auto valid=[&](moveit::core::RobotState * candidate,
                         const moveit::core::JointModelGroup * group_joints,const double * values) {
      for(size_t j=0;j<predecessor.size();++j)
        if(!std::isfinite(values[j]) || std::abs(values[j]-predecessor[j])>.20)return false;
      candidate->setJointGroupPositions(group_joints,values);
      candidate->update();
      return candidate->satisfiesBounds() && !scene.isStateColliding(*candidate,"",false);
    };
    if(!state.setFromIK(joints,waypoint,"ur5e_tool0",.05,valid))
      return reject("no continuous collision-free IK continuation");
    state.update();
    const auto & fk=state.getGlobalLinkTransform("ur5e_tool0");
    if((fk.translation()-waypoint.translation()).norm()>.001 ||
        Eigen::Quaterniond(fk.linear()).angularDistance(Eigen::Quaterniond(waypoint.linear()))>.01)
      return reject("Cartesian waypoint residual");
    path.addSuffixWayPoint(state,0.);
  }
  trajectory_processing::TimeOptimalTrajectoryGeneration timing(.0001,.02,.00001);
  if(!timing.computeTimeStamps(path,velocity_scale,acceleration_scale))
    return reject("time parameterization failed");
  moveit_msgs::msg::RobotTrajectory trajectory;
  path.getRobotTrajectoryMsg(trajectory);

  const auto actual_scene=unpack("r5_released_tea_retreat_recheck");
  if(!actual_scene || !world_confirms_release(*actual_scene) ||
      !checkNativeQuintic(node,model,trajectory,reader,true,0.,0.,&*actual_scene))
    return reject("live released scene or native LIN trajectory rejected");
  const auto actual_start=group.getCurrentState(.35);
  const auto & joint_path=trajectory.joint_trajectory;
  if(!actual_start || joint_path.joint_names.size()!=joints->getVariableCount() ||
      joint_path.points.front().positions.size()!=joint_path.joint_names.size())
    return reject("measured trajectory start unavailable");
  for(size_t j=0;j<joint_path.joint_names.size();++j)
    if(std::abs(actual_start->getVariablePosition(joint_path.joint_names[j])-
                joint_path.points.front().positions[j])>.01)
      return reject("measured start changed before execution");
  if(halt.load() || std::chrono::steady_clock::now()>=deadline)return reject("execution admission deadline or halt");
  RCLCPP_INFO(logger,"R5_TEA_RETREAT accepted %d continued waypoints, %.6f m, wall %.6f s",
      steps,distance,std::chrono::duration<double>(std::chrono::steady_clock::now()-begin_wall).count());
  return trajectory;
}
}  // namespace

MoveArmAction::MoveArmAction(const std::string & name, const BT::NodeConfig & config)
: BT::StatefulActionNode(name, config)
{
  node_ = config.blackboard->get<rclcpp::Node::SharedPtr>("node");
  if (!node_) {
    throw std::runtime_error("MoveArmAction: Could not find 'node' on blackboard");
  }
  transforms_ = missionTransforms(config.blackboard, node_->get_clock());
  // Initialize MoveGroupInterface
  move_group_ = std::make_shared<moveit::planning_interface::MoveGroupInterface>(node_,
      "robot_arm");
  move_group_->startStateMonitor();
}

BT::PortsList MoveArmAction::providedPorts()
{
  return {
    BT::InputPort<geometry_msgs::msg::PoseStamped>("target_pose"),
    BT::InputPort<moveit_msgs::msg::RobotTrajectory>("checked_trajectory","Optional exact preflighted trajectory; no replanning"),
    BT::InputPort<double>("max_target_age",0.0,"Optional Stage3 observation age gate; zero preserves legacy behavior"),
    BT::InputPort<double>("z_offset"),
    BT::InputPort<double>("x_offset"),
    BT::InputPort<std::string>("named_pose"),
    BT::InputPort<std::string>("joint_positions","","Optional checked Stage3 arm joint seed, semicolon separated"),
    BT::InputPort<std::string>("phase"),
    BT::InputPort<std::string>("step"),
    BT::InputPort<int>("step_index"),
    BT::InputPort<std::string>("planner_id"),
    BT::InputPort<double>("velocity_scaling"),
    BT::InputPort<double>("acceleration_scaling"),
    // Optional: SRDF named state to use as IK seed for PTP moves.
    // Seeding prevents Pilz/KDL from picking an elbow-flipped solution.
    BT::InputPort<std::string>("arm_config")
  };
}

BT::NodeStatus MoveArmAction::onStart()
{
  started_ = false;

  std::string phase = "UNKNOWN_PHASE";
  std::string step = "UNKNOWN_STEP";
  step_idx_ = 0;
  getInput("phase", phase);
  getInput("step", step);
  getInput("step_index", step_idx_);

  updateBlackboardFeedback(config().blackboard, phase, step, step_idx_);
  const char *retry_option=std::getenv("MIE1075_R5_SALT_SCENE_REPLAN");
  const bool salt_replan_allowed=step=="GRASP" && retry_option &&
    std::string_view(retry_option)=="1" && kitchenPayload(node_).target_class=="salt_jar";
  if(step=="GRASP")config().blackboard->set("r5_salt_pre_execution_reject",false);

  std::string named_pose;
  geometry_msgs::msg::PoseStamped target_pose;
  moveit_msgs::msg::RobotTrajectory checked;const bool has_checked=getInput("checked_trajectory",checked).has_value() &&
      (step!="GRASP" || !checked.joint_trajectory.points.empty());
  bool has_named = getInput("named_pose", named_pose).has_value() && !named_pose.empty();
  bool has_target = getInput("target_pose", target_pose).has_value();

  std::string joint_text;getInput("joint_positions",joint_text);std::vector<double> joint_values;
  const bool has_joints=!joint_text.empty();
  if(has_joints){
    try {std::istringstream stream(joint_text);std::string item;while(std::getline(stream,item,';')){size_t end=0;double value=std::stod(item,&end);if(end!=item.size()||!std::isfinite(value))throw std::runtime_error("invalid joint value");joint_values.push_back(value);}if(joint_values.size()!=6)throw std::runtime_error("expected six arm joints");}
    catch(const std::exception &e){reportFailure(config().blackboard,e.what(),step_idx_);return BT::NodeStatus::FAILURE;}
  }
  if (!has_named && !has_target && !has_joints) {
    reportFailure(config().blackboard, "Neither 'named_pose' nor 'target_pose' provided",
        step_idx_);
    return BT::NodeStatus::FAILURE;
  }

  std::string planner_id_override = "";
  getInput("planner_id", planner_id_override);

  std::string arm_config_seed = "";
  getInput("arm_config", arm_config_seed);

  double velocity_scaling = 0.8;
  double acceleration_scaling = 0.8;
  bool has_vel_scale = getInput("velocity_scaling", velocity_scaling).has_value();
  bool has_acc_scale = getInput("acceleration_scaling", acceleration_scaling).has_value();

  // Compute final target pose with offsets and yaw alignment if has_target is true
  if (has_target) {
    double max_age=0.;getInput("max_target_age",max_age);
    if(max_age>0) {
      const double age=(node_->now()-rclcpp::Time(target_pose.header.stamp)).seconds();
      if(!std::isfinite(age)||age<0||age>max_age) {
        reportFailure(config().blackboard,"Stage3 stale/future grasp target",step_idx_);
        return BT::NodeStatus::FAILURE;
      }
    }
  }
  if (has_target && !has_checked) {
    double z_offset = 0.0;
    getInput("z_offset", z_offset);
    double x_offset = 0.0;
    getInput("x_offset", x_offset);

    double yaw = 0.0;
    geometry_msgs::msg::PoseStamped base_pose;
    bool has_base_pose = false;
    if (phase == "PICK_PHASE") {
      has_base_pose = config().blackboard->get("optimized_pick_base_pose", base_pose);
    } else if (phase == "PLACE_PHASE") {
      has_base_pose = config().blackboard->get("optimized_place_base_pose", base_pose);
    }

    if (has_base_pose) {
      double base_x = base_pose.pose.position.x;
      double base_y = base_pose.pose.position.y;
      double dx = target_pose.pose.position.x - base_x;
      double dy = target_pose.pose.position.y - base_y;
      yaw = std::atan2(dy, dx);
      if (planner_id_override == "LIN") {
        // Visual correction changes the point, not the established grasp axis.
        // Keep the approach orientation through grasp/lift and place descent.
        const auto & q = base_pose.pose.orientation;
        yaw = std::atan2(2.0 * (q.w * q.z + q.x * q.y),
            1.0 - 2.0 * (q.y * q.y + q.z * q.z));
      }
      RCLCPP_INFO(node_->get_logger(),
          "MoveArmAction: Aligned grasp yaw to %.2f rad based on base pos (%.2f, %.2f) and target (%.2f, %.2f)",
        yaw, base_x, base_y, target_pose.pose.position.x, target_pose.pose.position.y);
    } else {
      RCLCPP_WARN(node_->get_logger(),
          "MoveArmAction: Could not find optimized base pose on blackboard for phase %s. Using default yaw = 0.0",
        phase.c_str());
    }

    // Set horizontal grasp orientation (90 deg pitch rotated by yaw around Z)
    double half_yaw = yaw * 0.5;
    target_pose.pose.orientation.x = -0.70710678 * std::sin(half_yaw);
    target_pose.pose.orientation.y = 0.70710678 * std::cos(half_yaw);
    target_pose.pose.orientation.z = 0.70710678 * std::sin(half_yaw);
    target_pose.pose.orientation.w = 0.70710678 * std::cos(half_yaw);

    if (x_offset != 0.0) {
      // Negate: yaw points FROM base TOWARD object, so subtracting places
      // the TCP between the base and the object (standoff on the base side).
      target_pose.pose.position.x -= x_offset * std::cos(yaw);
      target_pose.pose.position.y -= x_offset * std::sin(yaw);
    }
    if (z_offset != 0.0) {
      target_pose.pose.position.z += z_offset;
    }

    RCLCPP_INFO(node_->get_logger(),
        "MoveArmAction: Planning to target pose in frame: %s (x: %.3f, y: %.3f, z: %.3f, offset_x: %.3f, offset_z: %.3f)",
      target_pose.header.frame_id.c_str(), target_pose.pose.position.x, target_pose.pose.position.y,
        target_pose.pose.position.z, x_offset, z_offset);
  }

  if (has_target && !has_checked && planner_id_override == "LIN") {
    // Local Cartesian segments must retain the actual grasp orientation.
    // AMCL can update map->odom after the approach; reusing a map-frame yaw
    // would then invalidate the start of an otherwise straight descent.
    try {
      geometry_msgs::msg::PoseStamped local_target;
      target_pose.header.stamp = rclcpp::Time(0);
      transforms_->buffer.transform(target_pose, local_target, move_group_->getPlanningFrame(),
          tf2::durationFromSec(2.0));
      local_target.pose.orientation = move_group_->getCurrentPose("ur5e_tool0").pose.orientation;
      local_target.header.stamp = rclcpp::Time(0);
      target_pose = local_target;
    } catch (const tf2::TransformException & ex) {
      reportFailure(config().blackboard,
          std::string("Could not resolve local Cartesian target: ") + ex.what(), step_idx_);
      return BT::NodeStatus::FAILURE;
    }
  }

  const char *stow_retry_option=std::getenv("MIE1075_R5_SALT_STOW_RETRY");
  const bool checked_scene_stow=stow_retry_option && std::string_view(stow_retry_option)=="1" &&
      step=="STOW_FOR_SCENE_RETRY" && has_named && named_pose=="stowed" &&
      planner_id_override=="OMPL" && kitchenPayload(node_).target_class=="salt_jar";
  const char * tea_retreat_option=std::getenv("MIE1075_R5_SEEDED_TEA_RETREAT");
  const bool seeded_tea_retreat=tea_retreat_option && std::string_view(tea_retreat_option)=="1" &&
      phase=="PLACE_PHASE" && step=="RETREAT_PLACE" && planner_id_override=="LIN" &&
      has_target && !has_checked && node_->get_parameter_or<bool>("continuous_mode",false) &&
      kitchenPayload(node_).target_class=="tea_box";
  const char * tea_redock_option=std::getenv("MIE1075_R5_OWNED_TEA_REDOCK_STOW");
  const bool owned_tea_redock_stow=tea_redock_option && std::string_view(tea_redock_option)=="1" &&
      phase=="PICK_PHASE" && step=="STOW_FOR_PICKUP_REDOCK" && has_named && named_pose=="stowed" &&
      planner_id_override=="PTP" && !has_checked && node_->get_parameter_or<bool>("continuous_mode",false) &&
      kitchenPayload(node_).target_class=="tea_box";
  std::shared_ptr<ArmExecutionChannel> arm_execution;
  if ((step=="REACH_PICKUP" && (has_named || has_joints)) || checked_scene_stow || seeded_tea_retreat || owned_tea_redock_stow) {
    (void)config().blackboard->get("arm_execution", arm_execution);
  }
  if (checked_scene_stow && (!arm_execution || !node_->get_parameter_or<bool>("verify_native_quintic",false))) {
    reportFailure(config().blackboard,"Salt scene stow requires owned execution and native validation",step_idx_);
    return BT::NodeStatus::FAILURE;
  }
  if (owned_tea_redock_stow &&
      (!arm_execution || !node_->get_parameter_or<bool>("verify_native_quintic",false))) {
    reportFailure(config().blackboard,"Tea redock stow requires owned execution and native validation",step_idx_);
    return BT::NodeStatus::FAILURE;
  }
  const char * tea_redock_plan_option=std::getenv("MIE1075_R5_OWNED_TEA_REDOCK_STOW_PLAN");
  const bool owned_tea_redock_plan=owned_tea_redock_stow && tea_redock_plan_option &&
      std::string_view(tea_redock_plan_option)=="1";
  std::shared_ptr<ArmExecutionChannel> tea_redock_plan_channel;
  if (owned_tea_redock_plan &&
      (!config().blackboard->get("pickup_plan_channel", tea_redock_plan_channel) || !tea_redock_plan_channel)) {
    reportFailure(config().blackboard,"Tea redock stow planning requires the owned plan channel",step_idx_);
    return BT::NodeStatus::FAILURE;
  }
  bounded_arm_halt_ = arm_execution ? std::make_shared<std::atomic_bool>(false) : nullptr;
  // Start execution in background thread to avoid blocking BT tick
  future_ = std::async(std::launch::async,
      [this, phase, step, checked, has_checked, salt_replan_allowed, has_named, has_target, has_joints, joint_values, named_pose, target_pose, planner_id_override,
      velocity_scaling, acceleration_scaling, has_vel_scale, has_acc_scale, arm_config_seed,
      arm_execution, checked_scene_stow, seeded_tea_retreat, owned_tea_redock_stow, tea_redock_plan_channel, halt=bounded_arm_halt_]() {
  std::shared_ptr<PlanningSceneReader> native_scene_reader;
  (void)config().blackboard->get("scene_reader", native_scene_reader);

        if(has_checked) {
          const auto fail=moveit::core::MoveItErrorCode(moveit_msgs::msg::MoveItErrorCodes::INVALID_MOTION_PLAN);
          if(!node_->get_parameter_or<bool>("continuous_mode",false)||checked.joint_trajectory.points.size()<2)return fail;
          auto current=move_group_->getCurrentState(.5);if(!current)return fail;const auto &trajectory=checked.joint_trajectory;
          if(trajectory.joint_names.size()!=6||trajectory.points.front().positions.size()!=6)return fail;
          for(size_t k=0;k<6;++k){if(std::find(current->getRobotModel()->getVariableNames().begin(),current->getRobotModel()->getVariableNames().end(),trajectory.joint_names[k])==current->getRobotModel()->getVariableNames().end()||std::abs(current->getVariablePosition(trajectory.joint_names[k])-trajectory.points.front().positions[k])>.01)return fail;}
          const bool linear_checked_approach=(phase=="PICK_PHASE" && step=="GRASP") ||
            node_->get_parameter_or<std::string>("continuous_place_planner","")=="SEEDED_CARTESIAN";
          std::optional<moveit_msgs::msg::PlanningScene> grasp_scene;
          std::string planned_revision, checked_revision;
          if (salt_replan_allowed) {
            if (!config().blackboard->get("r7_validated_grasp_scene",planned_revision)) return fail;
            grasp_scene = readPlanningScene(node_,native_scene_reader,"grasp_revision_pre_execution",1023,2);
            if (!grasp_scene) return fail;
            checked_revision = graspSceneRevision(*grasp_scene);
          }
          const auto * scene = grasp_scene ? &*grasp_scene : nullptr;
          const bool valid =
            checkNativeQuintic(node_,move_group_->getRobotModel(),checked,native_scene_reader,linear_checked_approach,0.,0.,scene) &&
            checkNativeQuintic(node_,move_group_->getRobotModel(),checked,native_scene_reader,linear_checked_approach,.020,.005,scene);
          if (salt_replan_allowed) {
            auto latest = readPlanningScene(node_,native_scene_reader,"grasp_revision_after_validation",1023,2);
            if (!latest) return fail;
            const auto latest_revision = graspSceneRevision(*latest);
            const bool changed_during_check = latest_revision != checked_revision;
            const bool replannable = changed_during_check || (!valid && checked_revision != planned_revision);
            if (replannable) config().blackboard->set("r5_salt_pre_execution_reject",true);
            RCLCPP_INFO(node_->get_logger(),
              "R7_GRASP_SCENE plan=%s checked=%s latest=%s native_pass=%d current_scene_replan=%d source_ns=%ld",
              planned_revision.c_str(),checked_revision.c_str(),latest_revision.c_str(),
              int(valid),int(replannable),static_cast<long>(rclcpp::Time(target_pose.header.stamp).nanoseconds()));
            if (changed_during_check) return fail;
          }
          if (!valid) return fail;
          moveit::planning_interface::MoveGroupInterface::Plan plan;plan.trajectory=checked;moveit::core::robotStateToRobotStateMsg(*current,plan.start_state);RCLCPP_INFO(node_->get_logger(),"Executing exact checked segment %s; measured start within 0.01 rad and native PVA/collision rechecked",step.c_str());auto evidence=node_->create_publisher<moveit_msgs::msg::RobotTrajectory>("/stage3/execution_trajectory",10);evidence->publish(checked);return move_group_->execute(plan);
        }
        std::string pipeline = "pilz_industrial_motion_planner";
        std::string planner = "";
        bool fallback_allowed = false;

        if (!planner_id_override.empty()) {
          if (planner_id_override == "OMPL") {
            pipeline = "ompl";
            planner = "";
            fallback_allowed = false;
          } else if (planner_id_override == "PTP") {
            pipeline = "pilz_industrial_motion_planner";
            planner = "PTP";
            fallback_allowed = true;
          } else if (planner_id_override == "LIN") {
            pipeline = "pilz_industrial_motion_planner";
            planner = "LIN";
            fallback_allowed = false;
          }
        } else {
          if (has_named || has_joints) {
            pipeline = "pilz_industrial_motion_planner";
            planner = "PTP";
            fallback_allowed = true;
          } else if (has_target) {
            pipeline = "pilz_industrial_motion_planner";
            planner = "LIN";
            fallback_allowed = false;
          }
        }

        // Apply scaling factors (LIN defaults to 0.05 for stability, PTP/others default to 0.8, user overrides preferred)
        double final_vel_scale = 0.8;
        double final_acc_scale = 0.8;
        if (planner == "LIN") {
          final_vel_scale = 0.05;
          final_acc_scale = 0.05;
        }
        if (has_vel_scale) {
          final_vel_scale = velocity_scaling;
        }
        if (has_acc_scale) {
          final_acc_scale = acceleration_scaling;
        }

        move_group_->setMaxVelocityScalingFactor(final_vel_scale);
        move_group_->setMaxAccelerationScalingFactor(final_acc_scale);
        RCLCPP_INFO(node_->get_logger(),
            "MoveArmAction: Set scaling factors - velocity: %.2f, acceleration: %.2f",
            final_vel_scale, final_acc_scale);

        // Apply path constraints only for LIN Cartesian moves
        if (pipeline == "pilz_industrial_motion_planner" && planner == "LIN" && has_target) {
          moveit_msgs::msg::Constraints path_constraints;
          moveit_msgs::msg::OrientationConstraint ocm;
          ocm.link_name = move_group_->getEndEffectorLink();
          ocm.header.frame_id =
          target_pose.header.frame_id.empty() ? move_group_->getPlanningFrame() :
          target_pose.header.frame_id;
          ocm.orientation = target_pose.pose.orientation;
          ocm.absolute_x_axis_tolerance = 0.02; // roll
          ocm.absolute_y_axis_tolerance = 0.02; // pitch
          ocm.absolute_z_axis_tolerance = 2 * M_PI; // yaw
          ocm.weight = 1.0;
          path_constraints.orientation_constraints.push_back(ocm);
          move_group_->setPathConstraints(path_constraints);
          RCLCPP_INFO(node_->get_logger(),
          "MoveArmAction: Set path orientation constraints for LIN Cartesian approach (roll/pitch tolerance: 0.02)");
        } else {
          move_group_->clearPathConstraints();
        }

        // Always plan from the actual current robot state
        move_group_->setStartStateToCurrentState();
        if (!arm_config_seed.empty() && planner == "PTP" && has_target) {
          RCLCPP_INFO(node_->get_logger(),
            "MoveArmAction: arm_config='%s' noted; KDL IK will seed from current state (arm "
            "should already be near this configuration)", arm_config_seed.c_str());
        }

        // Set target on move_group
        if (has_named) {
          if (!move_group_->setNamedTarget(named_pose)) {
            RCLCPP_ERROR(node_->get_logger(), "MoveArmAction: Failed to set named target: '%s'",
            named_pose.c_str());
            return moveit::core::MoveItErrorCode(
            moveit_msgs::msg::MoveItErrorCodes::INVALID_ROBOT_STATE);
          }
        } else if(has_joints){
          if(!move_group_->setJointValueTarget(joint_values))return moveit::core::MoveItErrorCode(moveit_msgs::msg::MoveItErrorCodes::INVALID_ROBOT_STATE);
        } else if (has_target) {
          if (!move_group_->setPoseTarget(target_pose)) {
            RCLCPP_ERROR(node_->get_logger(), "MoveArmAction: Failed to set pose target");
            return moveit::core::MoveItErrorCode(
            moveit_msgs::msg::MoveItErrorCodes::INVALID_ROBOT_STATE);
          }
        }

        // Set planning pipeline/planner
        move_group_->setPlanningPipelineId(pipeline);
        if (!planner.empty()) {
          move_group_->setPlannerId(planner);
        }

        RCLCPP_INFO(node_->get_logger(),
        "MoveArmAction: Planning attempt with pipeline: %s, planner: %s", pipeline.c_str(),
        planner.c_str());

        moveit::planning_interface::MoveGroupInterface::Plan plan;
        if (checked_scene_stow) {
          const auto failure=moveit::core::MoveItErrorCode(moveit_msgs::msg::MoveItErrorCodes::INVALID_MOTION_PLAN);
          const auto begin=std::chrono::steady_clock::now();
          const auto deadline=begin+std::chrono::seconds(8);
          const double previous_planning_time=move_group_->getPlanningTime();
          bool accepted=false;
          // These retries are only new plans for a stationary empty arm.
          // No motion is requested until the exact candidate passes the live scene gate.
          for (int attempt=1;attempt<=3 && !halt->load() && std::chrono::steady_clock::now()<deadline;++attempt) {
            const auto remaining=std::chrono::duration<double>(deadline-std::chrono::steady_clock::now()).count();
            if (remaining<.4) break;
            move_group_->setPlanningTime(std::min(2.,remaining-.3));
            move_group_->setStartStateToCurrentState();
            const auto status=move_group_->plan(plan);
            const bool native_pass=status==moveit::core::MoveItErrorCode::SUCCESS &&
                !halt->load() && std::chrono::steady_clock::now()<deadline &&
                checkNativeQuintic(node_,move_group_->getRobotModel(),plan.trajectory,native_scene_reader);
            bool start_pass=false;
            if (native_pass) {
              const auto current=move_group_->getCurrentState(.35);
              const auto &trajectory=plan.trajectory.joint_trajectory;
              start_pass=current && trajectory.joint_names.size()==6 && trajectory.points.size()>1 &&
                  trajectory.points.front().positions.size()==6;
              for (size_t joint=0;start_pass && joint<6;++joint) {
                const auto &names=current->getRobotModel()->getVariableNames();
                const auto &name=trajectory.joint_names[joint];
                start_pass=std::find(names.begin(),names.end(),name)!=names.end() &&
                    std::abs(current->getVariablePosition(name)-trajectory.points.front().positions[joint])<=.01;
              }
            }
            accepted=native_pass && start_pass && !halt->load() && std::chrono::steady_clock::now()<deadline;
            RCLCPP_INFO(node_->get_logger(),
              "R5_SALT_STOW_CANDIDATE attempt=%d planner=%d native=%d current_start=%d accepted=%d elapsed_s=%.6f",
              attempt,status.val,native_pass,start_pass,accepted,
              std::chrono::duration<double>(std::chrono::steady_clock::now()-begin).count());
            if (accepted) break;
          }
          move_group_->setPlanningTime(previous_planning_time);
          if (!accepted) return failure;
        } else {
          const auto plan_stow_or_original=[&](){
            if (!tea_redock_plan_channel) return move_group_->plan(plan);
            moveit_msgs::msg::MotionPlanRequest request;
            move_group_->constructMotionPlanRequest(request);
            RCLCPP_INFO(node_->get_logger(), "R5_TEA_REDOCK_STOW_PLAN pipeline=%s planner=%s",
                request.pipeline_id.c_str(), request.planner_id.c_str());
            return tea_redock_plan_channel->planOnly(request,*halt,plan);
          };
          moveit::core::MoveItErrorCode plan_res = plan_stow_or_original();

          if (plan_res != moveit::core::MoveItErrorCode::SUCCESS) {
            RCLCPP_WARN(node_->get_logger(), "MoveArmAction: Primary planning failed with code: %d",
            plan_res.val);

            if(seeded_tea_retreat && arm_execution && halt){
              const auto retreat=seededReleasedTeaRetreat(node_,*move_group_,native_scene_reader,target_pose,
                                                         *halt,final_vel_scale,final_acc_scale);
              if(!retreat)return plan_res;
              plan.trajectory=*retreat;
            }else if (fallback_allowed) {
              RCLCPP_INFO(node_->get_logger(),
              "MoveArmAction: Fallback allowed. Retrying with OMPL...");
              move_group_->setPlanningPipelineId("ompl");
              move_group_->setPlannerId("");
              move_group_->clearPathConstraints();

              // Set target again
              if (has_named) {
                move_group_->setNamedTarget(named_pose);
              } else if(has_joints){
                move_group_->setJointValueTarget(joint_values);
              } else if (has_target) {
                move_group_->setPoseTarget(target_pose);
              }

              plan_res = plan_stow_or_original();
              if (plan_res != moveit::core::MoveItErrorCode::SUCCESS) {
                RCLCPP_ERROR(node_->get_logger(),
                "MoveArmAction: Fallback planning also failed with code: %d", plan_res.val);
                return plan_res;
              }
              RCLCPP_INFO(node_->get_logger(), "MoveArmAction: Fallback planning succeeded.");
            } else {
              RCLCPP_ERROR(node_->get_logger(),
              "MoveArmAction: Primary planning failed and fallback is NOT allowed. Aborting.");
              return plan_res;
            }
          } else {
            RCLCPP_INFO(node_->get_logger(), "MoveArmAction: Primary planning succeeded.");
          }

          if(node_->get_parameter_or<bool>("verify_native_quintic",false)&&!checkNativeQuintic(node_,move_group_->getRobotModel(),plan.trajectory,native_scene_reader,pipeline=="pilz_industrial_motion_planner"&&planner=="LIN"&&has_target))return moveit::core::MoveItErrorCode(moveit_msgs::msg::MoveItErrorCodes::INVALID_MOTION_PLAN);
        }
        // The final-demo mustard carry must be checked with the same positive
        // uncertainty envelope used to qualify physical transport, not only the
        // nominal attached shape. The original/default and other classes retain
        // their validated route. Counter transfer already checks this envelope.
        if(node_->get_parameter_or<bool>("continuous_loaded_profile_required",false)
            && kitchenPayload(node_).target_class=="mustard_bottle"
            && phase=="PICK_PHASE" && step=="RETREAT"
            && !checkNativeQuintic(node_,move_group_->getRobotModel(),plan.trajectory,native_scene_reader,
                 pipeline=="pilz_industrial_motion_planner"&&planner=="LIN"&&has_target,.020,.010))
          return moveit::core::MoveItErrorCode(moveit_msgs::msg::MoveItErrorCodes::INVALID_MOTION_PLAN);
        RCLCPP_INFO(node_->get_logger(), "MoveArmAction: Executing planned trajectory...");
        if(node_->get_parameter_or<bool>("stage3_capture_trajectories",false)) {
          auto evidence=node_->create_publisher<moveit_msgs::msg::RobotTrajectory>("/stage3/execution_trajectory",10);
          evidence->publish(plan.trajectory);
        }
        if (owned_tea_redock_stow) {
          RCLCPP_INFO(node_->get_logger(),
              "R5_TEA_REDOCK_STOW routing the already checked trajectory to the owned execution channel");
        }
        const auto exec_res = arm_execution
            ? arm_execution->execute(plan.trajectory, *halt)
            : move_group_->execute(plan);

        // Always clear path constraints after execution
        move_group_->clearPathConstraints();

        return exec_res;
  });

  started_ = true;
  return BT::NodeStatus::RUNNING;
}


BT::NodeStatus MoveArmAction::onRunning()
{
  if (started_) {
    if (future_.wait_for(std::chrono::seconds(0)) == std::future_status::ready) {
      moveit::core::MoveItErrorCode result = future_.get();
      if (result == moveit::core::MoveItErrorCode::SUCCESS) {
        RCLCPP_INFO(node_->get_logger(), "MoveArmAction: Motion completed successfully.");
        return BT::NodeStatus::SUCCESS;
      } else {
        reportFailure(config().blackboard,
            "Arm movement failed with error code: " + std::to_string(result.val), step_idx_);
        return BT::NodeStatus::FAILURE;
      }
    }
  }
  return BT::NodeStatus::RUNNING;
}

void MoveArmAction::onHalted()
{
  if (bounded_arm_halt_) {
    bounded_arm_halt_->store(true);
  } else if (move_group_) {
    RCLCPP_INFO(node_->get_logger(), "MoveArmAction: Halted. Stopping active arm movement.");
    move_group_->stop();
  }
  if (future_.valid()) {
    future_.wait();
  }
}

}  // namespace pick_place_orchestrator
