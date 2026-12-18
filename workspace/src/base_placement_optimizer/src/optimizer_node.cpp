// Copyright 2026 Mobile Manipulator Project
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <functional>
#include <limits>
#include <memory>
#include <mutex>
#include <string>
#include <string_view>
#include <thread>
#include <vector>

#include "base_placement_optimizer/optimizer_node.hpp"
#include "base_placement_optimizer/decision_ranker.hpp"
#include "base_placement_optimizer/local_optimizer_receipt.hpp"
#include <geometric_shapes/shapes.h>
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"
#include "tf2_eigen/tf2_eigen.hpp"

namespace base_placement_optimizer
{

BasePlacementOptimizerNode::BasePlacementOptimizerNode(const rclcpp::NodeOptions & options)
: Node("base_placement_optimizer_node", options)
{
  RCLCPP_INFO(this->get_logger(), "Initializing BasePlacementOptimizerNode");

  // Declare parameters
  map_frame_ = this->declare_parameter("map_frame", "map");
  planning_group_ = this->declare_parameter("planning_group", "robot_arm");
  costmap_topic_ = this->declare_parameter("costmap_topic", "/global_costmap/costmap");
  // reach_radius: nominal distance from target object to robot base center.
  // The sweep now covers [reach_radius-0.20, reach_radius+0.60] so that
  // IK solutions at larger stand-offs (needed to clear table inflation) are
  // also considered.
  reach_radius_ = this->declare_parameter("reach_radius", 0.80);
  angular_samples_ = this->declare_parameter("angular_samples", 16);
  ik_timeout_ = this->declare_parameter("ik_timeout", 0.050);  // Raised from 0.010 to match kinematics.yaml budget
  alpha_ = this->declare_parameter("alpha", 0.5);
  // max_nav_distance: candidates farther than this from the robot's current
  // pose are discarded.  12 m is safely within any of our test maps while
  // still allowing cross-room navigation (~7 m pick-to-place distance).
  max_nav_distance_ = this->declare_parameter("max_nav_distance", 12.0);
  robot_base_frame_ = this->declare_parameter("robot_base_frame", "base_footprint");
  // target_clearance_radius: minimum XY distance a candidate base pose must
  // maintain from the TARGET OBJECT in the map frame.  This guards against
  // choosing a pose that will fall inside the costmap inflation zone once
  // the table becomes visible to the LIDAR (table is often beyond sensor
  // range during optimization).  Formula:
  //   table_half_width (≈0.25) + robot_front_length (0.495) + safety_margin (0.05) ≈ 0.80
  // Default 0.80 m ensures no physical collision while remaining within reach.
  target_clearance_radius_ = this->declare_parameter("target_clearance_radius", 0.80);
  // grasp_x_offset / grasp_z_offset: must match the values used in the BT XML
  // MoveArm nodes so the optimizer validates the actual grasp goal pose.
  grasp_x_offset_ = this->declare_parameter("grasp_x_offset", 0.03);
  grasp_z_offset_ = this->declare_parameter("grasp_z_offset", 0.15);

  this->declare_parameter("continuous_candidate_scene_transform",false);
  // Initialize TF
  tf_buffer_ = std::make_shared<tf2_ros::Buffer>(this->get_clock());
  tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

  // Initialize MoveIt (requires robot_description parameter to be available)
  rclcpp::NodeOptions loader_options;
  loader_options.automatically_declare_parameters_from_overrides(true);
  auto node_for_loader = std::make_shared<rclcpp::Node>("robot_model_loader_node", loader_options);

  // Note: For a real component, robot_description is usually passed via parameters to this node,
  // but robot_model_loader can also fetch it if standard topics/parameters are set.
  planning_scene_monitor_ = std::make_shared<planning_scene_monitor::PlanningSceneMonitor>(
      node_for_loader, "robot_description");

  const bool continuous_scene_audit = this->declare_parameter("continuous_scene_audit", false);
  if (planning_scene_monitor_->getPlanningScene()) {
    if (continuous_scene_audit) {
      // MoveGroup publishes this scene. The optimizer is a consumer.
      planning_scene_monitor_->stopPublishingPlanningScene();
      planning_scene_monitor_->startSceneMonitor("/monitored_planning_scene");
      planning_scene_monitor_->startStateMonitor("/joint_states", "");
    } else {
      planning_scene_monitor_->startSceneMonitor("/planning_scene");
      planning_scene_monitor_->startWorldGeometryMonitor();
      planning_scene_monitor_->startStateMonitor("/joint_states", "/attached_collision_object");
    }
    robot_model_ = planning_scene_monitor_->getRobotModel();
    RCLCPP_INFO(this->get_logger(), "Successfully loaded PlanningSceneMonitor and RobotModel.");
  } else {
    RCLCPP_ERROR(this->get_logger(),
        "Failed to load PlanningSceneMonitor! IK validation will fail.");
    robot_model_ = nullptr;
  }

  if (continuous_scene_audit) {
    continuous_scene_audit_=this->create_service<moveit_msgs::srv::GetPlanningScene>(
      "/continuous/optimizer_scene_audit",
      [this](const std::shared_ptr<moveit_msgs::srv::GetPlanningScene::Request>,
             std::shared_ptr<moveit_msgs::srv::GetPlanningScene::Response> response) {
        const auto start = std::chrono::steady_clock::now();
        const auto locked_at = [&]() {
          planning_scene_monitor::LockedPlanningSceneRO scene(planning_scene_monitor_);
          const auto acquired = std::chrono::steady_clock::now();
          if (scene) {
            scene->getPlanningSceneMsg(response->scene);
          }
          return acquired;
        }();
        const auto done = std::chrono::steady_clock::now();
        nlohmann::json event = {
          {"operation", "optimizer_scene_readback"},
          {"monotonic_s", std::chrono::duration<double>(start.time_since_epoch()).count()},
          {"ros_s", now().seconds()},
          {"lock_wait_ms", std::chrono::duration<double, std::milli>(locked_at - start).count()},
          {"snapshot_ms", std::chrono::duration<double, std::milli>(done - locked_at).count()},
          {"world_objects", response->scene.world.collision_objects.size()},
          {"attachments", response->scene.robot_state.attached_collision_objects.size()}
        };
        RCLCPP_INFO(get_logger(), "MIE1075_R3_SCENE %s", event.dump().c_str());
      });
  }

  using namespace std::placeholders;

  // Costmap subscriber
  costmap_sub_ = this->create_subscription<nav_msgs::msg::OccupancyGrid>(
    costmap_topic_, rclcpp::QoS(1).reliable().transient_local(),
    std::bind(&BasePlacementOptimizerNode::costmap_callback, this, _1));

  action_server_ = rclcpp_action::create_server<OptimizePlacement>(
    this,
    "optimize_placement",
    std::bind(&BasePlacementOptimizerNode::handle_goal, this, _1, _2),
    std::bind(&BasePlacementOptimizerNode::handle_cancel, this, _1),
    std::bind(&BasePlacementOptimizerNode::handle_accepted, this, _1));
  receipt_server_=create_service<Receipt>("optimize_placement_receipt",
    std::bind(&BasePlacementOptimizerNode::read_proposal,this,_1,_2));
}

void BasePlacementOptimizerNode::record_proposal(
    uint64_t request_id, OptimizePlacement::Result::ConstSharedPtr result)
{
  if (!request_id) return;
  if (const auto handoff=local_receipt::location(request_id); !handoff.empty()) {
    bool committed=false;
    try {
      committed=local_receipt::write(handoff,request_id,*result);
    } catch (const std::exception & error) {
      RCLCPP_WARN(get_logger(),"R5_BASE_LOCAL_RECEIPT producer error: %s",error.what());
    }
    RCLCPP_INFO(get_logger(),"R5_BASE_LOCAL_RECEIPT producer request=%lu committed=%d",
                static_cast<unsigned long>(request_id),committed);
  }
  const std::lock_guard<std::mutex> lock(proposal_mutex_);
  if (proposals_.size()>=4) proposals_.pop_front();
  proposals_.push_back({request_id,std::chrono::steady_clock::now(),std::move(result)});
}

void BasePlacementOptimizerNode::read_proposal(
    const Receipt::Request::SharedPtr request, const Receipt::Response::SharedPtr response)
{
  response->request_id=request->request_id;
  OptimizePlacement::Result::ConstSharedPtr result;
  {
    const std::lock_guard<std::mutex> lock(proposal_mutex_);
    const auto now=std::chrono::steady_clock::now();
    for (const auto & proposal: proposals_) {
      if (proposal.request_id==request->request_id && now-proposal.completed<std::chrono::seconds(12)) {
        result=proposal.result;
        break;
      }
    }
  }
  response->found=bool(result);
  RCLCPP_INFO(get_logger(),"R5_BASE_RECEIPT service request=%lu found=%d",
              static_cast<unsigned long>(request->request_id),response->found);
  if (!result) return;
  response->success=result->success;
  response->error_reason=result->error_reason;
  response->base_pose=result->base_pose;
  response->manipulability_score=result->manipulability_score;
  response->path_distance=result->path_distance;
  response->composite_score=result->composite_score;
  response->selected_candidate=result->selected_candidate;
  response->preview_poses=result->preview_poses;
  response->preview_candidate_ids=result->preview_candidate_ids;
}

BasePlacementOptimizerNode::~BasePlacementOptimizerNode()
{
}

rclcpp_action::GoalResponse BasePlacementOptimizerNode::handle_goal(
  const rclcpp_action::GoalUUID & uuid,
  std::shared_ptr<const OptimizePlacement::Goal> goal)
{
  (void)uuid;
  RCLCPP_INFO(this->get_logger(), "Received goal request for target pose in frame: %s",
      goal->target_pose.header.frame_id.c_str());
  return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
}

rclcpp_action::CancelResponse BasePlacementOptimizerNode::handle_cancel(
  const std::shared_ptr<GoalHandleOptimizePlacement> goal_handle)
{
  RCLCPP_INFO(this->get_logger(), "Received request to cancel goal");
  (void)goal_handle;
  return rclcpp_action::CancelResponse::ACCEPT;
}

void BasePlacementOptimizerNode::handle_accepted(
  const std::shared_ptr<GoalHandleOptimizePlacement> goal_handle)
{
  // This needs to return quickly to avoid blocking the executor, so spin up a new thread
  std::thread{std::bind(&BasePlacementOptimizerNode::execute, this, std::placeholders::_1),
    goal_handle}.detach();
}

void BasePlacementOptimizerNode::execute(
  const std::shared_ptr<GoalHandleOptimizePlacement> goal_handle)
{
  RCLCPP_INFO(this->get_logger(), "Executing goal");

  auto feedback = std::make_shared<OptimizePlacement::Feedback>();
  auto result = std::make_shared<OptimizePlacement::Result>();

  // TBD: Actual logic goes here.

  auto goal = goal_handle->get_goal();
  const auto publish_result=[&](bool passed) {
    if (passed) goal_handle->succeed(result);
    else goal_handle->abort(result);
    record_proposal(goal->request_id,result);
  };

  feedback->current_phase = "TRANSFORMING_POSE";
  goal_handle->publish_feedback(feedback);

  // 1. TF Transform
  geometry_msgs::msg::PoseStamped map_target_pose;
  if (goal->target_pose.header.frame_id != map_frame_) {
    try {
      // Small timeout for fail-fast
      auto transform = tf_buffer_->lookupTransform(
        map_frame_, goal->target_pose.header.frame_id,
        tf2::TimePointZero, tf2::durationFromSec(0.05));
      tf2::doTransform(goal->target_pose, map_target_pose, transform);
    } catch (const tf2::TransformException & ex) {
      RCLCPP_ERROR(this->get_logger(), "TF Transform failed: %s", ex.what());
      result->success = false;
      result->error_reason = "TRANSFORM_FAILED";
      publish_result(false);
      return;
    }
  } else {
    map_target_pose = goal->target_pose;
  }

  // 2. Validate RobotModel
  if (!robot_model_) {
    result->success = false;
    result->error_reason = "NO_ROBOT_MODEL";
    publish_result(false);
    return;
  }

  feedback->current_phase = "SAMPLING_CANDIDATES";
  goal_handle->publish_feedback(feedback);

  const auto planning_scene = [&]() {
    planning_scene_monitor::LockedPlanningSceneRO locked(planning_scene_monitor_);
    return planning_scene::PlanningScene::clone(locked);
  }();
  moveit::core::RobotState robot_state = planning_scene->getCurrentState();
  const moveit::core::JointModelGroup * joint_model_group =
    robot_model_->getJointModelGroup(planning_group_);

  if (!joint_model_group) {
    result->success = false;
    result->error_reason = "INVALID_PLANNING_GROUP";
    publish_result(false);
    return;
  }

  // The fixed robot model and monitored world both use the LIVE base frame.
  // Re-express all obstacles into each hypothetical candidate frame in a
  // private scene; never mutate the shared scene or discard world objects.
  const bool local=goal->local_manipulation;
  const bool reframe_scene=local || get_parameter("continuous_candidate_scene_transform").as_bool();
  Eigen::Isometry3d T_map_live=Eigen::Isometry3d::Identity();
  if(reframe_scene){
    try{
      auto stamped=tf_buffer_->lookupTransform(map_frame_,planning_scene->getPlanningFrame(),tf2::TimePointZero,tf2::durationFromSec(.2));
      if(std::abs((now()-rclcpp::Time(stamped.header.stamp)).seconds())>.5)throw std::runtime_error("stale candidate-scene TF");
      T_map_live=tf2::transformToEigen(stamped).matrix();
    }catch(const std::exception &e){result->success=false;result->error_reason=std::string("CANDIDATE_SCENE_TF: ")+e.what();publish_result(false);return;}
  }

  // Target object pose in map frame
  Eigen::Isometry3d T_map_obj;
  tf2::fromMsg(map_target_pose.pose, T_map_obj);

  // Take single costmap snapshot
  nav_msgs::msg::OccupancyGrid::SharedPtr costmap_snapshot;
  {
    std::lock_guard<std::mutex> lock(costmap_mutex_);
    costmap_snapshot = latest_costmap_;
  }

  const auto started = std::chrono::steady_clock::now();
  const char * path = std::getenv("MIE1075_BASE_RANKER");
  const std::vector<std::string> fields = {
    "target_forward_m", "target_left_m", "target_height_m", "heading_error_rad",
    "footprint_clearance_m", "approach_displacement_m", "endpoint_max_joint_delta_rad", "is_salt", "is_mustard", "is_tea"};
  const char * hash = std::getenv("MIE1075_BASE_RANKER_SHA256");
  const char * run_id = std::getenv("MIE1075_RUN_ID");
  std::unique_ptr<mie1075::DecisionRanker> ranker;
  nlohmann::json rows = nlohmann::json::array();
  const std::array<std::array<double,3>,14> offsets = {{
    {0.,0.,0.},{-.055,-.03,-.055},{.055,-.03,.055},
    {-.055,-.055,0.},{.055,-.055,0.},{0.,-.065,0.},
    {-.105,-.018,-.105},{.105,-.018,.105},{-.105,-.054,.075},{.105,-.054,-.075},
    {-.095,.018,0.},{-.045,.012,.035},{.045,.012,-.035},{0.,-.095,0.}}};
  if (local) {
    const auto & dock = goal->nominal_dock_pose;
    const auto age = (now() - rclcpp::Time(goal->target_pose.header.stamp)).seconds();
    const bool known_class = goal->target_class == "salt_jar" ||
      goal->target_class == "mustard_bottle" || goal->target_class == "tea_box";
    if (dock.size() != 3 || !known_class || goal->target_pose.header.frame_id != map_frame_ ||
      age < 0. || age > .5 || !costmap_snapshot || costmap_snapshot->header.frame_id != map_frame_ ||
      std::abs((now()-rclcpp::Time(costmap_snapshot->header.stamp)).seconds()) > 3. ||
      !T_map_obj.matrix().allFinite()) {
      result->success = false;
      const double costmap_age=costmap_snapshot ?
        (now()-rclcpp::Time(costmap_snapshot->header.stamp)).seconds() :
        std::numeric_limits<double>::infinity();
      result->error_reason = "INVALID_LOCAL_SELECTION_INPUT";
      RCLCPP_WARN(get_logger(),"Local base input rejected: target_age_s=%.6f costmap_age_s=%.6f target_frame=%s "
        "costmap_frame=%s dock_size=%zu class_supported=%d target_finite=%d",
        age,costmap_age,goal->target_pose.header.frame_id.c_str(),
        costmap_snapshot ? costmap_snapshot->header.frame_id.c_str() : "<missing>",
        dock.size(),known_class,T_map_obj.matrix().allFinite());
      publish_result(false);
      return;
    }
    try {
      if (path && *path) {
        ranker = std::make_unique<mie1075::DecisionRanker>(path, "r3_manipulation_base_pose_v2", fields);
      }
    } catch (const std::exception & error) {
      result->success = false;
      result->error_reason = error.what();
      publish_result(false);
      return;
    }
  }

  const auto enabled=[](const char * name){
    const char * value=std::getenv(name);
    return value && std::string_view(value)=="1";
  };
  const bool tea_west_preview=local && goal->has_excluded_candidate && !ranker &&
    goal->target_class=="tea_box" && enabled("MIE1075_R8_TEA_WEST_PREVIEW") &&
    enabled("MIE1075_R4_BASE_LOOKAHEAD");
  auto audit = [&](int selected) {
    if (!local) return;
    const auto & target=map_target_pose.pose;
    nlohmann::json record = {{"schema","r3_manipulation_base_pose_v2"},
      {"run_id",run_id ? run_id : ""},{"target_class",goal->target_class},
      {"candidate_generator",tea_west_preview ?
        "r8_counter_corridor_with_tea_west_preview_v1" : "r3_counter_corridor_projection_v1"},
      {"source_stamp_ns",rclcpp::Time(goal->target_pose.header.stamp).nanoseconds()},
      {"frame",map_frame_},
      {"observed_target_position_xyz",{target.position.x,target.position.y,target.position.z}},
      {"observed_target_orientation_xyzw",{target.orientation.x,target.orientation.y,target.orientation.z,target.orientation.w}},
      {"source",ranker ? "learned" :
        (std::getenv("MIE1075_R2_EXPLORE") ? "training_seeded_base_sample" : "geometric")},
      {"model_sha256",hash ? hash : ""},{"selected_candidate",selected},
      {"excluded_previous_candidate",goal->has_excluded_candidate?goal->excluded_candidate:-1},
      {"latency_ms",std::chrono::duration<double,std::milli>(
        std::chrono::steady_clock::now()-started).count()},
      {"ordered_features",fields},{"candidates",rows}};
    RCLCPP_INFO(get_logger(),"MIE1075_BASE_SELECTION %s",record.dump().c_str());
  };

  const auto observed_start = robot_state;

  // 3. Radial Sampling
  struct Candidate
  {
    double x, y, theta;
    double score;
    double manipulability;
    double path_distance;
    int id;
    double target_forward;
    double target_lateral;
  };
  std::vector<Candidate> valid_candidates;

  for (int i = 0; i < (local ? static_cast<int>(offsets.size()) : angular_samples_); ++i) {
    if (goal_handle->is_canceling()) {
      result->success = false;
      result->error_reason = "CANCELED";
      goal_handle->canceled(result);
      return;
    }

    double angle = (2.0 * M_PI * i) / angular_samples_;
    // The robot should face the object
    double ctheta = angle + M_PI; // point inwards

    // Sweep up to the configured reach radius; do not spend the manipulation
    // margin on extra parking distance before visual alignment and lifting.
    // The target_clearance_radius_ ensures we do not choose a pose that is
    // physically in collision with the table. The upper limit ensures we
    // stay within kinematic reach of the arm.
    double r_min = target_clearance_radius_;
    // Allow one costmap-cell clearance margin when the minimum lies on a cell edge.
    double r_max = local ? r_min : std::max(r_min + 0.04, reach_radius_);
    for (double r = r_min; r <= r_max + 1e-4; r += 0.02) {
      double cx = map_target_pose.pose.position.x + r * std::cos(angle);
      double cy = map_target_pose.pose.position.y + r * std::sin(angle);

      if (local) {
        const auto & dock = goal->nominal_dock_pose;
        const auto & offset = offsets.at(i);
        const double shift = i == 0 ? 0. : std::clamp(T_map_obj.translation().x()-dock[0],-.04,.04);
        cx = dock[0]+offset[0]+shift;
        cy = dock[1]+offset[1];
        ctheta = dock[2]+offset[2];
      }
      // Clip alternatives using the full front overhang including the lidar.
      // Keep the nominal pose intact as the geometric reference.
      const double requested_y=cy;
      const auto projected_front=[](double yaw){
        return .542646*std::abs(std::sin(yaw))+.36*std::abs(std::cos(yaw));
      };
      const double worst_front=std::max({
        projected_front(ctheta-.025),projected_front(ctheta),projected_front(ctheta+.025)});
      const double precision_boundary=3.75-worst_front-.010;
      if(local && i!=0)cy=std::min(cy,precision_boundary-.001);
      auto row = nlohmann::json{{"id",i},{"pose",{cx,cy,ctheta}},
        {"requested_y_m",requested_y},{"front_boundary_y_m",precision_boundary}};
      const double table_gap = 3.75-cy-.505*std::abs(std::sin(ctheta))-.36*std::abs(std::cos(ctheta));
      if (local) {
        if (goal->has_excluded_candidate && i == goal->excluded_candidate) {
          row["rejection"] = "previous_connected_pool_rejected";
          rows.push_back(row);
          continue;
        }
        // Use the same front overhang as continuous precision docking and
        // allow the measured final heading tolerance in the forward projection.
        const double precision_clearance=3.75-cy-worst_front;
        row["precision_front_clearance_m"]=precision_clearance;
        if(precision_clearance<.010){
          row["rejection"]="precision_front_clearance";
          rows.push_back(row);
          continue;
        }
        bool safe = table_gap >= .035;
        // The checked final approach starts 20 cm south along the candidate heading.
        for (int step = 0; step <= 5 && safe; ++step) {
          const double back = step*.04;
          safe = is_candidate_safe(cx-back*std::cos(ctheta),cy-back*std::sin(ctheta),
            ctheta,costmap_snapshot);
        }
        if (!safe) {
          row["rejection"] = "footprint_or_final_approach";
          rows.push_back(row);
          continue;
        }
      }

      // Geometric clearance guard: reject candidates too close to the target
      // object XY.  The table is often outside LIDAR range when the optimizer
      // runs, so the costmap cannot be relied upon for this check.
      double dist_to_target = std::hypot(
        cx - map_target_pose.pose.position.x,
        cy - map_target_pose.pose.position.y);
      if (!local && dist_to_target < target_clearance_radius_) {
        continue;
      }

      // US2: Obstacle Check (Full footprint check against live costmap)
      if (!is_candidate_safe(cx, cy, ctheta, costmap_snapshot)) {
        continue;
      }

      // Create candidate transform (T_map_base)
      Eigen::Isometry3d T_map_base = Eigen::Isometry3d::Identity();
      T_map_base.translation() = Eigen::Vector3d(cx, cy, 0.0);
      T_map_base.linear() = Eigen::AngleAxisd(ctheta, Eigen::Vector3d::UnitZ()).toRotationMatrix();

      // Compute the actual grasp goal pose that MoveArm will target:
      // - Shift position by grasp_x_offset_ along the object→base direction
      //   (i.e. the direction from the object toward the robot base in XY).
      // - Add grasp_z_offset_ in Z.
      // - Apply horizontal side-grasp orientation (90° pitch, rotated by yaw).
      // This must match move_arm_action.cpp lines 100-113 exactly.
      Eigen::Vector3d obj_pos_map = T_map_obj.translation();
      Eigen::Vector3d base_pos_map(cx, cy, 0.0);
      Eigen::Vector3d obj_to_base_xy = (base_pos_map - obj_pos_map);
      obj_to_base_xy.z() = 0.0;
      double dist_xy = obj_to_base_xy.norm();
      Eigen::Vector3d obj_to_base_dir =
        dist_xy > 1e-3 ?
        Eigen::Vector3d(obj_to_base_xy / dist_xy) :
        Eigen::Vector3d::UnitX();
      double grasp_yaw = std::atan2(obj_to_base_dir.y(), obj_to_base_dir.x()) + M_PI;
      if (local) {
        grasp_yaw = ctheta;
        if (goal->target_class == "tea_box") {
          const auto axis = T_map_obj.linear().col(1);
          grasp_yaw = std::atan2(axis.y(), axis.x());
          if (std::cos(grasp_yaw-ctheta)<0.) grasp_yaw += M_PI;
        }
        obj_to_base_dir = Eigen::Vector3d(-std::cos(grasp_yaw),-std::sin(grasp_yaw),0.);
      }

      auto grasp_in_base = [&](double yaw, const Eigen::Vector3d & approach_back) {
        Eigen::Isometry3d target = Eigen::Isometry3d::Identity();
        target.translation() = obj_pos_map + (local ? .055 : grasp_x_offset_) * approach_back +
          Eigen::Vector3d(0., 0., local ? (goal->target_class == "tea_box" ? .04 : .025) : grasp_z_offset_);
        const double half = yaw * .5;
        const double c = .70710678 * std::cos(half);
        const double s = .70710678 * std::sin(half);
        target.linear() = Eigen::Quaterniond(c, -s, c, s).normalized().toRotationMatrix();
        return Eigen::Isometry3d(T_map_base.inverse() * target);
      };

      planning_scene::PlanningScenePtr candidate_scene;
      if(reframe_scene){
        candidate_scene=planning_scene->diff();candidate_scene->decoupleParent();
        const Eigen::Isometry3d delta=T_map_base.inverse()*T_map_live;
        for(const auto &id:candidate_scene->getWorld()->getObjectIds())
          if(!candidate_scene->getWorldNonConst()->moveObject(id,delta))throw std::runtime_error("candidate world transform failed: "+id);
      }
      // Run IK against the effective grasp pose (not the raw object pose)
      moveit::core::GroupStateValidityCallbackFn collision_callback =
        [&planning_scene,&candidate_scene](moveit::core::RobotState * rs, const moveit::core::JointModelGroup * jmg,
        const double * joint_group_variable_values) {
          rs->setJointGroupPositions(jmg, joint_group_variable_values);
          rs->update();
          return !(candidate_scene ? candidate_scene->isStateColliding(*rs,jmg->getName()) : planning_scene->isStateColliding(*rs, jmg->getName()));
        };

      double endpoint_delta = 0.;
      auto endpoints_feasible = [&](double yaw, const Eigen::Vector3d & approach_back) {
        if (local) robot_state = observed_start;
        const auto grasp = grasp_in_base(yaw, approach_back);
        if (!robot_state.setFromIK(joint_model_group, grasp, ik_timeout_, collision_callback)) {
          return false;
        }
        if (!local) return true;
        auto pre_state = robot_state;
        auto lift_state = robot_state;
        auto pre_pose = grasp;
        pre_pose.translation() += .11 * (T_map_base.linear().transpose() * approach_back);
        auto lift_pose = grasp;
        lift_pose.translation().z() += .15;
        if (!pre_state.setFromIK(joint_model_group, pre_pose, ik_timeout_, collision_callback) ||
           !lift_state.setFromIK(joint_model_group, lift_pose, ik_timeout_, collision_callback)) {
          row["rejection"] = "pregrasp_or_lift_endpoint_ik";
          return false;
        }
        endpoint_delta = 0.;
        for (const auto & name : joint_model_group->getVariableNames()) {
          const double q = robot_state.getVariablePosition(name);
          endpoint_delta = std::max(endpoint_delta, std::abs(std::remainder(pre_state.getVariablePosition(name)-q,2*M_PI)));
          endpoint_delta = std::max(endpoint_delta, std::abs(std::remainder(lift_state.getVariablePosition(name)-q,2*M_PI)));
        }
        return true;
      };

      bool ik_valid = endpoints_feasible(grasp_yaw, obj_to_base_dir);
      const char * tea_face_option = std::getenv("MIE1075_R2_TEA_NARROW_FACE");
      if (!ik_valid && local && goal->target_class == "tea_box" &&
          tea_face_option && std::string(tea_face_option) == "1") {
        const double narrow_direction = grasp_yaw + M_PI / 2.;
        const double narrow_yaw = std::cos(narrow_direction - ctheta) >= 0. ?
          narrow_direction : narrow_direction - M_PI;
        row["broad_face_rejection"] = row.value("rejection", "grasp_ik_or_collision");
        row.erase("rejection");
        const Eigen::Vector3d back(-std::cos(narrow_yaw), -std::sin(narrow_yaw), 0.);
        ik_valid = endpoints_feasible(narrow_yaw, back);
        row["narrow_face_admitted"] = ik_valid;
      }
      if (local && !ik_valid) {
        if (!row.contains("rejection")) row["rejection"] = "grasp_ik_or_collision";
        rows.push_back(row);
      }
      if (ik_valid) {
        // Guard: reject candidates that are farther from the robot's current
        // pose than max_nav_distance_.  This prevents NavFn from receiving a
        // goal that lies outside the navigable/mapped region of the costmap.
        double nav_dist_to_candidate = std::numeric_limits<double>::max();
        try {
          auto tf_stamped = tf_buffer_->lookupTransform(
            map_frame_, robot_base_frame_,
            tf2::TimePointZero, tf2::durationFromSec(0.1));
          double rx = tf_stamped.transform.translation.x;
          double ry = tf_stamped.transform.translation.y;
          nav_dist_to_candidate = std::hypot(cx - rx, cy - ry);
        } catch (const tf2::TransformException & ex) {
          RCLCPP_WARN_THROTTLE(
            get_logger(), *get_clock(), 2000,
            "BasePlacementOptimizer: TF lookup for max_nav_distance guard failed: %s", ex.what());
          // If TF is unavailable, allow the candidate through rather than
          // discarding potentially good solutions.
        }

        if (nav_dist_to_candidate > max_nav_distance_) {
          RCLCPP_DEBUG(get_logger(),
            "Pruning candidate (%.2f, %.2f): %.2f m > max_nav_distance %.2f m",
            cx, cy, nav_dist_to_candidate, max_nav_distance_);
          continue;
        }

        double manipulability = compute_manipulability(robot_state, joint_model_group);
        // Rank travel from the current robot pose, not the sampled radius.
        // Radius-only scoring makes all sides of the table equivalent and can
        // send a visual re-parking correction around the entire table.
        double distance = nav_dist_to_candidate;
        double dist_score = 1.0 / (1.0 + distance);
        double score = (alpha_ * manipulability) + ((1.0 - alpha_) * dist_score);

        double target_forward=0.;
        double target_lateral=0.;
        if (local) {
          const Eigen::Vector3d relative = T_map_base.inverse()*T_map_obj.translation();
          target_forward=relative.x();
          target_lateral=relative.y();
          const auto & dock = goal->nominal_dock_pose;
          const double heading_error = std::atan2(relative.y(),relative.x());
          const double displacement = std::hypot(cx-dock[0],cy-dock[1]);
          const std::vector<double> features = {relative.x(),relative.y(),relative.z(),
            heading_error,table_gap,displacement,endpoint_delta,double(goal->target_class=="salt_jar"),
            double(goal->target_class=="mustard_bottle"),double(goal->target_class=="tea_box")};
          score = ranker ? ranker->score(features) : -std::abs(heading_error)-displacement;
          row["features"] = features;
          row["score"] = score;
          rows.push_back(row);
        }
        valid_candidates.push_back({cx, cy, ctheta, score, manipulability, distance,i,target_forward,target_lateral});
      }
    }
  }

  if (!valid_candidates.empty()) {
    auto best = std::max_element(valid_candidates.begin(), valid_candidates.end(),
        [](const Candidate & a, const Candidate & b) {return a.score < b.score;});
    // The deterministic control tries the already measured nominal station
    // whenever it is admissible. Small bearing estimates do not establish that
    // re-docking will improve a connected motion. The explicit fallback and
    // learned selector can still select the same screened alternatives.
    if (local && !ranker) {
      auto nominal=std::find_if(valid_candidates.begin(),valid_candidates.end(),
        [](const Candidate &candidate){return candidate.id==0;});
      if (nominal!=valid_candidates.end()) best=nominal;
    }
    const char * explore = std::getenv("MIE1075_R2_EXPLORE");
    const char * trial_seed = std::getenv("MIE1075_TRIAL_SEED");
    if (local && explore && std::string(explore)=="1" && trial_seed && *trial_seed) {
      // A seeded third of the development rounds keep the deterministic winner.
      // The remainder sample among already screened alternatives.
      const auto chooser=std::stoull(trial_seed);
      if(chooser%3)best=valid_candidates.begin()+((chooser/3)%valid_candidates.size());
    }

    result->success = true;
    result->base_pose.header.frame_id = map_frame_;
    result->base_pose.header.stamp = this->now();
    result->base_pose.pose.position.x = best->x;
    result->base_pose.pose.position.y = best->y;
    result->base_pose.pose.position.z = 0.0;

    tf2::Quaternion q;
    q.setRPY(0, 0, best->theta);
    result->base_pose.pose.orientation = tf2::toMsg(q);

    result->manipulability_score = best->manipulability;
    result->path_distance = best->path_distance;
    result->composite_score = best->score;
    result->selected_candidate = best->id;

    if(local && goal->has_excluded_candidate) {
      std::vector<Candidate> shortlist=valid_candidates;
      std::sort(shortlist.begin(),shortlist.end(),[](const Candidate &a,const Candidate &b){
        if(a.target_forward!=b.target_forward)return a.target_forward<b.target_forward;
        return a.id<b.id;
      });
      const char *diverse=std::getenv("MIE1075_R5_DIVERSE_BASE");
      const char *replan=std::getenv("MIE1075_R5_SALT_SCENE_REPLAN");
      const bool salt_replan=replan && std::string_view(replan)=="1" && goal->target_class=="salt_jar";
      const char *lateral_first_option=std::getenv("MIE1075_R5_PREVIEW_LATERAL_FIRST");
      const bool lateral_first=lateral_first_option && std::string_view(lateral_first_option)=="1" &&
        goal->target_class=="tea_box";
      const size_t preview_limit=(salt_replan||lateral_first)?4u:(diverse && std::string_view(diverse)=="1"?3u:2u);
      if(diverse && std::string_view(diverse)=="1"){
        std::vector<Candidate> selected;
        const auto add=[&](const Candidate &candidate){
          if(std::none_of(selected.begin(),selected.end(),[&](const Candidate &other){
            return std::hypot(other.x-candidate.x,other.y-candidate.y)<.035 &&
              std::abs(std::remainder(other.theta-candidate.theta,2.*M_PI))<.07;
          }))selected.push_back(candidate);
        };
        const auto lateral_probe=[&](){
          const auto shifted=std::max_element(shortlist.begin(),shortlist.end(),
            [&goal](const Candidate &a,const Candidate &b){
              return std::abs(a.x-goal->nominal_dock_pose[0])<std::abs(b.x-goal->nominal_dock_pose[0]);
            });
          add(*shifted);
        };
        if(lateral_first)lateral_probe();
        add(*best);
        if(salt_replan)lateral_probe();
        add(shortlist.front());
        const auto balanced=std::min_element(shortlist.begin(),shortlist.end(),[](const Candidate &a,const Candidate &b){
          return std::hypot(a.target_forward,a.target_lateral)<std::hypot(b.target_forward,b.target_lateral);
        });
        add(*balanced);
        const auto margin=std::max_element(shortlist.begin(),shortlist.end(),[](const Candidate &a,const Candidate &b){
          return a.manipulability<b.manipulability;
        });
        add(*margin);
        for(const auto &candidate:shortlist){
          if(selected.size()>=preview_limit)break;
          add(candidate);
        }
        shortlist=std::move(selected);
      }
      if(tea_west_preview){
        // The alternate enters only the private whole-task planning preview.
        // Keep the existing optimizer's fallback pose and original choices.
        const double heading=goal->nominal_dock_pose[2];
        const auto front=[](double yaw){
          return .542646*std::abs(std::sin(yaw))+.36*std::abs(std::cos(yaw));
        };
        const double projected_front=std::max({front(heading-.025),front(heading),front(heading+.025)});
        const double x=std::clamp(T_map_obj.translation().x()-.12,4.25,4.75);
        const double y=3.75-projected_front-.013;
        const double current_x=T_map_live.translation().x();
        const double current_y=T_map_live.translation().y();
        const double current_heading=std::atan2(T_map_live.linear()(1,0),T_map_live.linear()(0,0));
        const double outer_x=x-.20*std::cos(heading);
        const double outer_y=y-.20*std::sin(heading);
        const double direction_x=std::cos(heading);
        const double direction_y=std::sin(heading);
        const double current_along=(current_x-outer_x)*direction_x+(current_y-outer_y)*direction_y;
        const double reverse=std::max(0.,current_along);
        const double rear_x=current_x-reverse*direction_x;
        const double rear_y=current_y-reverse*direction_y;
        const double travel_heading=std::atan2(outer_y-rear_y,outer_x-rear_x);
        // The Nav2 static image deliberately rasterizes one 50 mm row south
        // of the west counter's exact declared edge. Keep the baseline
        // chassis raster test and every other full-footprint raster cell.
        // Re-evaluate only that known border with the authoritative box
        // geometry and the complete physical footprint during docking.
        std::vector<std::pair<Eigen::Vector2d,Eigen::Vector2d>> world_boxes;
        bool west_counter_verified=false, pickup_table_verified=false, east_counter_verified=false;
        bool complete_box_scene=true;
        for(const auto &id:planning_scene->getWorld()->getObjectIds()){
          if(id=="kitchen_floor")continue;
          const auto object=planning_scene->getWorld()->getObject(id);
          if(!object || object->shapes_.size()!=object->global_shape_poses_.size()){
            complete_box_scene=false;
            break;
          }
          for(size_t j=0;j<object->shapes_.size();++j){
            const auto *shape=object->shapes_[j].get();
            Eigen::Vector3d extent;
            if(const auto *box=dynamic_cast<const shapes::Box *>(shape)){
              extent=Eigen::Vector3d(box->size[0],box->size[1],box->size[2]);
            }else if(const auto *cylinder=dynamic_cast<const shapes::Cylinder *>(shape)){
              extent=Eigen::Vector3d(2.*cylinder->radius,2.*cylinder->radius,cylinder->length);
            }else{
              // Unknown scene shape invalidates the special raster-boundary route.
              complete_box_scene=false;
              continue;
            }
            const auto pose=T_map_live*object->global_shape_poses_[j];
            const Eigen::Vector3d half=pose.linear().cwiseAbs()*extent*.5;
            world_boxes.emplace_back(pose.translation().head<2>().eval(),half.head<2>().eval());
            const auto matches_edge=[&](double lo,double hi){
              return std::abs(pose.translation().y()-half.y()-3.75)<.002 &&
                std::abs(pose.translation().x()-half.x()-lo)<.002 &&
                std::abs(pose.translation().x()+half.x()-hi)<.002;
            };
            if(id=="kitchen_north_counter__mid")west_counter_verified=matches_edge(3.,4.2);
            if(id=="pick_table__col")pickup_table_verified=matches_edge(4.2,4.8);
            if(id=="kitchen_north_counter__east")east_counter_verified=matches_edge(4.8,7.15);
          }
        }
        const auto exact_static_safe=[&](double at_x,double at_y,double yaw){
          const Eigen::Vector2d u(std::cos(yaw),std::sin(yaw));
          const Eigen::Vector2d v(-u.y(),u.x());
          const Eigen::Vector2d center=Eigen::Vector2d(at_x,at_y)+(.542646-.505)*.5*u;
          constexpr double length=(.542646+.505)*.5;
          const std::array<Eigen::Vector2d,4> axes{Eigen::Vector2d::UnitX(),Eigen::Vector2d::UnitY(),u,v};
          for(const auto &[position,half]:world_boxes){
            const Eigen::Vector2d offset=position-center;
            bool separated=false;
            for(const auto &axis:axes){
              const double extent=length*std::abs(u.dot(axis))+.36*std::abs(v.dot(axis))+
                half.dot(axis.cwiseAbs());
              if(std::abs(offset.dot(axis))>extent){
                separated=true;
                break;
              }
            }
            if(!separated)return false;
          }
          return true;
        };
        unsigned border_checks=0;
        const auto safe=[&](double at_x,double at_y,double yaw){
          if(at_y+std::max({front(yaw-.025),front(yaw),front(yaw+.025)})>3.74 ||
             !is_candidate_safe(at_x,at_y,yaw,costmap_snapshot))return false;
          if(is_candidate_safe(at_x,at_y,yaw,costmap_snapshot,true))return true;
          if(!complete_box_scene || !west_counter_verified || !pickup_table_verified || !east_counter_verified ||
             !exact_static_safe(at_x,at_y,yaw-.025) || !exact_static_safe(at_x,at_y,yaw) ||
             !exact_static_safe(at_x,at_y,yaw+.025))return false;
          ++border_checks;
          return is_candidate_safe(at_x,at_y,yaw,costmap_snapshot,true,true);
        };
        const auto crossing=[&](double x0,double y0,double x1,double y1,double yaw){
          const int samples=std::max(1,int(std::ceil(std::hypot(x1-x0,y1-y0)/.025)));
          for(int step=0;step<=samples;++step){
            const double ratio=double(step)/samples;
            if(!safe(x0+(x1-x0)*ratio,y0+(y1-y0)*ratio,yaw))return false;
          }
          return true;
        };
        const auto turn=[&](double at_x,double at_y,double from,double to){
          const double angle=std::remainder(to-from,2.*M_PI);
          const int samples=std::max(1,int(std::ceil(std::abs(angle)/.05)));
          for(int step=0;step<=samples;++step)
            if(!safe(at_x,at_y,from+angle*step/samples))return false;
          return true;
        };
        const char * rejection=nullptr;
        if(std::abs(std::remainder(current_heading-heading,2.*M_PI))>.08 ||
           std::hypot(x-current_x,y-current_y)>.31 || reverse>.30){
          rejection="outside_bounded_nominal_redock_region";
        }else if(!crossing(current_x,current_y,rear_x,rear_y,heading)){
          rejection="full_footprint_reverse_corridor";
        }else if(!turn(rear_x,rear_y,heading,travel_heading) ||
                 !crossing(rear_x,rear_y,outer_x,outer_y,travel_heading) ||
                 !turn(outer_x,outer_y,travel_heading,heading)){
          rejection="full_footprint_lateral_corridor";
        }else if(!crossing(outer_x,outer_y,x,y,heading)){
          rejection="full_footprint_final_corridor";
        }
        constexpr int alternative_id=100;
        nlohmann::json alternative={{"id",alternative_id},{"pose",{x,y,heading}},
          {"mode","tea_west_full_sequence_preview_only"},{"precision_front_clearance_m",3.75-y-projected_front},
          {"registered_current_pose",{current_x,current_y,current_heading}},
          {"departure_and_outer",{rear_x,rear_y,outer_x,outer_y}},
          {"endpoint_screen","deferred_to_required_complete_sequence_preview"},
          {"counter_raster_exact_geometry_checks",border_checks},
          {"counter_raster_policy","original chassis raster plus full footprint; exact declared box SAT for the known static pickup boundary row"},
          {"direct_motion_authorized",false}};
        if(rejection){
          alternative["rejection"]=rejection;
        }else{
          auto preview=result->base_pose;
          preview.pose.position.x=x;
          preview.pose.position.y=y;
          preview.pose.orientation.z=std::sin(heading/2);
          preview.pose.orientation.w=std::cos(heading/2);
          result->preview_poses.push_back(preview);
          result->preview_candidate_ids.push_back(alternative_id);
        }
        rows.push_back(alternative);
      }
      const size_t regular_preview_budget=preview_limit-result->preview_poses.size();
      for(size_t i=0;i<std::min(regular_preview_budget,shortlist.size());++i){
        const auto &candidate=shortlist[i];
        auto preview=result->base_pose;
        preview.pose.position.x=candidate.x;
        preview.pose.position.y=candidate.y;
        preview.pose.orientation.z=std::sin(candidate.theta/2);
        preview.pose.orientation.w=std::cos(candidate.theta/2);
        result->preview_poses.push_back(preview);
        result->preview_candidate_ids.push_back(candidate.id);
      }
    }
    audit(best->id);
    publish_result(true);
    RCLCPP_INFO(this->get_logger(), "Successfully found base placement. Score: %.3f", best->score);
  } else {
    result->success = false;
    result->error_reason = "NO_VALID_CANDIDATES";
    audit(-1);
    publish_result(false);
    RCLCPP_INFO(this->get_logger(), "Failed to find any kinematically valid base placement.");
  }
}

void BasePlacementOptimizerNode::costmap_callback(const nav_msgs::msg::OccupancyGrid::SharedPtr msg)
{
  std::lock_guard<std::mutex> lock(costmap_mutex_);
  latest_costmap_ = msg;
}

bool BasePlacementOptimizerNode::is_candidate_safe(
  double x, double y, double theta,
  const nav_msgs::msg::OccupancyGrid::SharedPtr & costmap,
  bool full_docking_footprint, bool checked_counter_edge) const
{
  if (!costmap) {
    // If no costmap is available, assume safe
    return true;
  }

  // Base footprint (from nav2_params.yaml)
  const double front=full_docking_footprint?.542646:.495;
  const double back=full_docking_footprint?-.505:-.495;
  const double half_width=full_docking_footprint?.36:.34;
  const std::array<std::pair<double,double>,4> footprint{{
    {front,half_width},{front,-half_width},{back,-half_width},{back,half_width}
  }};

  // Sample points along the footprint boundary
  std::vector<std::pair<double, double>> check_points;
  check_points.push_back({0.0, 0.0}); // Also check center

  const int num_samples=full_docking_footprint?21:5;
  for (size_t i = 0; i < footprint.size(); ++i) {
    auto p1 = footprint[i];
    auto p2 = footprint[(i + 1) % footprint.size()];
    for (int j = 0; j < num_samples; ++j) {
      double t = static_cast<double>(j) / num_samples;
      check_points.push_back({
          p1.first + t * (p2.first - p1.first),
          p1.second + t * (p2.second - p1.second)
      });
    }
  }

  double cos_th = std::cos(theta);
  double sin_th = std::sin(theta);
  double origin_x = costmap->info.origin.position.x;
  double origin_y = costmap->info.origin.position.y;
  double resolution = costmap->info.resolution;

  for (const auto & pt : check_points) {
    // Transform footprint point to map frame
    double mx = x + pt.first * cos_th - pt.second * sin_th;
    double my = y + pt.first * sin_th + pt.second * cos_th;

    const double cell_x_coord=(mx-origin_x)/resolution;
    const double cell_y_coord=(my-origin_y)/resolution;
    const int cell_x=static_cast<int>(full_docking_footprint?std::floor(cell_x_coord):cell_x_coord);
    const int cell_y=static_cast<int>(full_docking_footprint?std::floor(cell_y_coord):cell_y_coord);

    if (cell_x < 0 || cell_x >= static_cast<int>(costmap->info.width) ||
      cell_y < 0 || cell_y >= static_cast<int>(costmap->info.height))
    {
      return false; // Out of bounds is not safe
    }

    int index = cell_y * costmap->info.width + cell_x;
    int8_t cost = costmap->data[index];

    bool is_center = (pt.first == 0.0 && pt.second == 0.0);
    if (is_center) {
      // Center safety: reject if inscribed-radius zone or lethal (cost >= 99) or unknown
      // This ensures the robot body center does not sit inside the inflation inscribed band
      if (cost >= 99 || cost < 0) {
        return false;
      }
    } else {
      // Footprint boundary safety: reject only if actual lethal (100) or unknown (-1)
      // Boundary points may sit in the inflated zone (cost 1..98) as long as they
      // don't intersect the obstacle itself
      const double row_lower=origin_y+cell_y*resolution;
      const double column_lower=origin_x+cell_x*resolution;
      const bool declared_counter_edge = checked_counter_edge &&
        std::abs(resolution-.05)<1e-6 && std::abs(row_lower-3.70)<1e-6 &&
        column_lower>=2.95-1e-6 && column_lower<=4.90+1e-6;
      if ((cost == 100 && !declared_counter_edge) || cost < 0) {
        return false;
      }
    }
  }

  return true;
}

double BasePlacementOptimizerNode::compute_manipulability(
  const moveit::core::RobotState & state,
  const moveit::core::JointModelGroup * jmg) const
{
  Eigen::MatrixXd jacobian;
  const moveit::core::LinkModel * link_model = state.getLinkModel(jmg->getLinkModelNames().back());
  if (!link_model) {return 0.0;}

  state.getJacobian(jmg, link_model, Eigen::Vector3d::Zero(), jacobian);

  // Yoshikawa's manipulability measure: sqrt(det(J * J^T))
  Eigen::MatrixXd j_jt = jacobian * jacobian.transpose();
  return std::sqrt(std::abs(j_jt.determinant()));
}

}  // namespace base_placement_optimizer

#include "rclcpp_components/register_node_macro.hpp"
RCLCPP_COMPONENTS_REGISTER_NODE(base_placement_optimizer::BasePlacementOptimizerNode)
