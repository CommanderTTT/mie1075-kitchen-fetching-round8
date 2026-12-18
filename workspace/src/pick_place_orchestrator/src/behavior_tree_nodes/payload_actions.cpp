#include "pick_place_orchestrator/evidence_paths.hpp"
#include "pick_place_orchestrator/planning_scene_reader.hpp"
#include <nlohmann/json.hpp>
#include "pick_place_orchestrator/kitchen_payload.hpp"
#include "pick_place_orchestrator/behavior_tree_nodes.hpp"
#include "shape_msgs/msg/solid_primitive.hpp"
#include <moveit_msgs/srv/apply_planning_scene.hpp>
#include <moveit_msgs/srv/get_planning_scene.hpp>
#include <cmath>
#include <thread>
#include <fstream>
#include <filesystem>
#include <optional>
#include <moveit_msgs/srv/get_state_validity.hpp>
#include <moveit_msgs/srv/get_position_fk.hpp>
#include <Eigen/Geometry>

namespace pick_place_orchestrator
{

// --- AttachPayloadAction ---

AttachPayloadAction::AttachPayloadAction(const std::string & name, const BT::NodeConfig & config)
: BT::SyncActionNode(name, config)
{
  node_ = config.blackboard->get<rclcpp::Node::SharedPtr>("node");
  if (!node_) {
    throw std::runtime_error("AttachPayloadAction: Could not find 'node' on blackboard");
  }
}

BT::PortsList AttachPayloadAction::providedPorts()
{
  return {
    BT::InputPort<std::string>("object_id", std::string("target_payload"),
        "ID of the payload object"),
    BT::InputPort<std::string>("attached_link", std::string("ur5e_tool0"),
        "Robot link to attach payload to"),
    BT::InputPort<bool>("strict_touch_links",false,"Disallow wrist-payload collisions"),
    BT::InputPort<geometry_msgs::msg::PoseStamped>("observed_pose"),
    BT::InputPort<double>("supported_center_z",-1.,"Known upright supported centre plus release clearance, in base_footprint"),
    BT::InputPort<double>("grasp_height_offset",0.,"TCP height above perceived cylinder centre"),
    BT::InputPort<double>("grasp_depth",.03,"Physical TCP standoff used during grasp, metres"),
    BT::InputPort<bool>("settle_grip",false,"Wait for stable supported grip before final model refresh"),
    BT::InputPort<bool>("use_grip_center",false,"Stage3 centre from current finger joint geometry"),
    BT::InputPort<std::string>("phase"),
    BT::InputPort<std::string>("step"),
    BT::InputPort<int>("step_index")
  };
}

BT::NodeStatus AttachPayloadAction::tick()
{
  std::string phase = "UNKNOWN_PHASE";
  std::string step = "UNKNOWN_STEP";
  int step_idx = 0;
  getInput("phase", phase);
  getInput("step", step);
  getInput("step_index", step_idx);

  updateBlackboardFeedback(config().blackboard, phase, step, step_idx);

  std::string object_id;
  std::string attached_link;
  getInput("object_id", object_id);
  if(object_id=="target_payload")object_id=payloadId(node_);
  getInput("attached_link", attached_link);

  RCLCPP_INFO(node_->get_logger(), "AttachPayloadAction: Attaching '%s' to link '%s'",
    object_id.c_str(), attached_link.c_str());

  std::shared_ptr<PlanningSceneReader> scene_reader;
  (void)config().blackboard->get("scene_reader", scene_reader);
  const auto read_scene = [&](const char * operation, unsigned int components, int attempts,
      std::chrono::milliseconds budget) {
    auto snapshot = readPlanningScene(node_, scene_reader, operation, components, attempts, budget);
    if (!snapshot) {
      reportFailure(config().blackboard,
        std::string("Payload scene read unavailable during ") + operation, step_idx);
    }
    return snapshot;
  };

  // 1. Create CollisionObject representing the payload
  moveit_msgs::msg::CollisionObject collision_object;
  collision_object.header.frame_id = attached_link;
  collision_object.id = object_id;

  // Match the physical cylinder in nav_workspace.sdf.
  shape_msgs::msg::SolidPrimitive primitive;
  primitive.type = shape_msgs::msg::SolidPrimitive::CYLINDER;
  primitive.dimensions.resize(2);
  const auto spec=kitchenPayload(node_);std::string style;node_->get_parameter_or("kitchen_grasp_style",style,std::string("side"));const bool top=spec.enabled&&style=="top";sensor_msgs::msg::JointState measured_js;std::vector<moveit_msgs::msg::AttachedCollisionObject> measured_attachments;
  primitive.dimensions[shape_msgs::msg::SolidPrimitive::CYLINDER_HEIGHT] = spec.height;
  primitive.dimensions[shape_msgs::msg::SolidPrimitive::CYLINDER_RADIUS] = spec.radius;
  if(spec.shape=="box")primitive=kitchenPrimitive(spec);

  // Center the cylinder at fingertips (Z axis offset of 0.03m)
  // Rotate by 90 degrees around Y axis to align the cylinder's height (Z axis)
  // with tool0's X axis (which points vertically in world coordinates when grasping).
  geometry_msgs::msg::Pose cylinder_pose;
  const double height=getInput<double>("grasp_height_offset").value();
  if(!std::isfinite(height)||height<0.||height>.15){reportFailure(config().blackboard,"Invalid cylinder grasp height",step_idx);return BT::NodeStatus::FAILURE;}
  cylinder_pose.position.x = height;
  cylinder_pose.position.y = 0.0;
  if(getInput<bool>("use_grip_center").value()) {
    using Components = moveit_msgs::msg::PlanningSceneComponents;
    unsigned int components = Components::ROBOT_STATE;
    if (spec.shape == "box") {
      components |= Components::ROBOT_STATE_ATTACHED_OBJECTS;
    }
    auto snapshot = read_scene("payload_grip_initial_read", components, 2, std::chrono::seconds(4));
    if (!snapshot) {
      return BT::NodeStatus::FAILURE;
    }
    auto js = snapshot->robot_state.joint_state;
    measured_attachments = snapshot->robot_state.attached_collision_objects;
    if (getInput<bool>("settle_grip").value()) {
      using Steady = std::chrono::steady_clock;
      const auto deadline = Steady::now() + std::chrono::seconds(6);
      auto stable = Steady::now();
      double anchor_l = NAN;
      double anchor_r = NAN;
      bool settled = false;
      while (Steady::now() < deadline) {
        double left = NAN;
        double right = NAN;
        for (size_t i = 0; i < js.name.size() && i < js.position.size(); ++i) {
          if (js.name[i] == "finger_left_joint") left = js.position[i];
          if (js.name[i] == "finger_right_joint") right = js.position[i];
        }
        if (!std::isfinite(left) || !std::isfinite(right) ||
          !std::isfinite(anchor_l) || std::abs(left - anchor_l) > .00025 ||
          std::abs(right - anchor_r) > .00025)
        {
          anchor_l = left;
          anchor_r = right;
          stable = Steady::now();
        } else if (Steady::now() - stable > std::chrono::milliseconds(500)) {
          settled = true;
          break;
        }
        std::this_thread::sleep_until(std::min(deadline, Steady::now() + std::chrono::milliseconds(50)));
        const auto remaining = std::chrono::duration_cast<std::chrono::milliseconds>(deadline - Steady::now());
        if (remaining <= std::chrono::milliseconds::zero()) {
          break;
        }
        auto fresh = read_scene("payload_grip_settle_read", components, 2,
          std::min(std::chrono::milliseconds(2000), remaining));
        if (!fresh) {
          return BT::NodeStatus::FAILURE;
        }
        js = fresh->robot_state.joint_state;
        measured_attachments = fresh->robot_state.attached_collision_objects;
      }
      if (!settled) {
        reportFailure(config().blackboard, "Supported grip did not settle across bounded scene reads", step_idx);
        return BT::NodeStatus::FAILURE;
      }
    }
    measured_js=js;double left=NAN,right=NAN;
    for(size_t i=0;i<js.name.size()&&i<js.position.size();++i){if(js.name[i]=="finger_left_joint")left=js.position[i];if(js.name[i]=="finger_right_joint")right=js.position[i];}
    if(!std::isfinite(left)||!std::isfinite(right)||std::abs(left-right)>.06||left<-.01||right<-.01||left>.06||right>.06||left+right<(spec.enabled?kitchenGraspWidth(spec)-.025:.035)||left+right>(spec.enabled?kitchenGraspWidth(spec)+.005:.065)){reportFailure(config().blackboard,"Invalid grip centre feedback",step_idx);return BT::NodeStatus::FAILURE;}
    cylinder_pose.position.y=(left-right)/2.;
    const double supported_z=getInput<double>("supported_center_z").value();
    if(supported_z>=0. && !top && !spec.enabled){
      if(!getInput<bool>("settle_grip").value()||!std::isfinite(supported_z))return BT::NodeStatus::FAILURE;
      GetPositionFK::Request request;
      request.header.frame_id = "base_footprint";
      request.fk_link_names = {"ur5e_tool0"};
      request.robot_state.is_diff = true;
      request.robot_state.joint_state = js;
      auto response = readMeasuredForwardKinematics(node_, scene_reader, request, "payload_support_reference_fk");
      if (!response || response->error_code.val != 1 || response->pose_stamped.size() != 1) {
        reportFailure(config().blackboard, "Unable to validate supported grip reference FK", step_idx);
        return BT::NodeStatus::FAILURE;
      }
      auto pose=response->pose_stamped[0].pose;Eigen::Matrix3d rotation=Eigen::Quaterniond(pose.orientation.w,pose.orientation.x,pose.orientation.y,pose.orientation.z).normalized().toRotationMatrix();if(rotation(2,0)>-.99)return BT::NodeStatus::FAILURE;
      const double calibrated=(supported_z-pose.position.z-rotation(2,1)*cylinder_pose.position.y-rotation(2,2)*getInput<double>("grasp_depth").value())/rotation(2,0);
      if(!std::isfinite(calibrated)||calibrated<(spec.enabled?height-.020:.05)||calibrated>(spec.enabled?height+.020:.15))return BT::NodeStatus::FAILURE;cylinder_pose.position.x=calibrated;
      RCLCPP_INFO(node_->get_logger(),"Stage3 supported payload height from actual FK and known support plane %.6f m (no model-pose input)",calibrated);
    }
    RCLCPP_INFO(node_->get_logger(),"Stage3 payload lateral centre from finger feedback %.6f m",cylinder_pose.position.y);
  }
  const double depth=getInput<double>("grasp_depth").value();
  if(!std::isfinite(depth)||depth<.02||depth>.055){reportFailure(config().blackboard,"Invalid grasp depth",step_idx);return BT::NodeStatus::FAILURE;}
  cylinder_pose.position.z = depth;
  cylinder_pose.orientation.x = 0.0;
  cylinder_pose.orientation.y = 0.70710678;
  cylinder_pose.orientation.z = 0.0;
  cylinder_pose.orientation.w = 0.70710678;

  if(spec.enabled&&!top){
    // New short classes preserve a semantic cap-up relative frame. Original
    // cylinder code above is intentionally unchanged (its shape is symmetric).
    cylinder_pose.orientation.y=-0.7071067811865476;cylinder_pose.orientation.w=0.7071067811865476;
    auto matrix=[](const geometry_msgs::msg::Pose &p){Eigen::Isometry3d t=Eigen::Isometry3d::Identity();t.translation()=Eigen::Vector3d(p.position.x,p.position.y,p.position.z);t.linear()=Eigen::Quaterniond(p.orientation.w,p.orientation.x,p.orientation.y,p.orientation.z).normalized().toRotationMatrix();return t;};
    Eigen::Isometry3d relative=matrix(cylinder_pose);bool had_observed_attachment=false;
    for(const auto &held:measured_attachments)if(held.object.id==object_id&&!held.object.primitive_poses.empty()){
      if(held.object.header.frame_id!=attached_link)return BT::NodeStatus::FAILURE;had_observed_attachment=true;
      bool origin=false;for(size_t i=0;i<held.object.subframe_names.size();++i)if(held.object.subframe_names[i]=="class_origin"){relative=matrix(held.object.pose)*matrix(held.object.subframe_poses[i]);origin=true;break;}
      if(!origin){if(held.object.primitives.size()!=1)return BT::NodeStatus::FAILURE;relative=matrix(held.object.pose)*matrix(held.object.primitive_poses.front());}
    }
    geometry_msgs::msg::PoseStamped observation;bool observed=getInput("observed_pose",observation).has_value();if(spec.shape=="box"&&!observed&&!had_observed_attachment){reportFailure(config().blackboard,"Cuboid refresh missing observed attached transform",step_idx);return BT::NodeStatus::FAILURE;}const double supported=getInput<double>("supported_center_z").value();
    if(observed||supported>=0.){
      GetPositionFK::Request request;
      request.header.frame_id = observed ? observation.header.frame_id : "base_footprint";
      request.fk_link_names = {attached_link};
      request.robot_state.is_diff = true;
      request.robot_state.joint_state = measured_js;
      auto response = readMeasuredForwardKinematics(node_, scene_reader, request, "payload_side_contact_fk");
      if (!response || response->error_code.val != 1 || response->pose_stamped.size() != 1) {
        reportFailure(config().blackboard, "Unable to validate side attachment FK", step_idx);
        return BT::NodeStatus::FAILURE;
      }
      auto tool = matrix(response->pose_stamped.front().pose);
      if(observed)relative=tool.inverse()*matrix(observation.pose);
      else{auto centre=tool*relative.translation();double delta=(supported-centre.z())/tool.linear()(2,0);if(tool.linear()(2,0)>-.99||!std::isfinite(delta)||std::abs(delta)>.020)return BT::NodeStatus::FAILURE;relative.translation().x()+=delta;}
    }
    relative.translation().y()=cylinder_pose.position.y;
    if(!relative.matrix().allFinite()||std::abs(relative.translation().x()-height)>.020||std::abs(relative.translation().z()-depth)>.020)return BT::NodeStatus::FAILURE;
    Eigen::Quaterniond q(relative.linear());cylinder_pose.position.x=relative.translation().x();cylinder_pose.position.y=relative.translation().y();cylinder_pose.position.z=relative.translation().z();cylinder_pose.orientation.x=q.x();cylinder_pose.orientation.y=q.y();cylinder_pose.orientation.z=q.z();cylinder_pose.orientation.w=q.w();
    RCLCPP_INFO(node_->get_logger(),"Short side attachment: observed/FK relative transform preserved with semantic cap axis; no simulator pose input");
  }

  if(top){
    const double grip_y=cylinder_pose.position.y;
    cylinder_pose.position.x=0.;cylinder_pose.position.y=grip_y;cylinder_pose.position.z=height;cylinder_pose.orientation.x=1.;cylinder_pose.orientation.y=0.;cylinder_pose.orientation.z=0.;cylinder_pose.orientation.w=0.;
    // MoveIt normalizes an attached primitive into object.pose plus a local
    // primitive_poses transform. Preserve BOTH; reading the primitive alone
    // silently loses the measured object-to-tool displacement/orientation.
    for(const auto &held:measured_attachments)if(held.object.id==object_id&&!held.object.primitive_poses.empty()){
      if(held.object.header.frame_id!=attached_link)return BT::NodeStatus::FAILURE;
      for(const auto &p:{held.object.pose,held.object.primitive_poses.front()}){
        Eigen::Quaterniond q(p.orientation.w,p.orientation.x,p.orientation.y,p.orientation.z);
        if(!std::isfinite(q.norm())||q.norm()<1e-9||!std::isfinite(p.position.x)||!std::isfinite(p.position.y)||!std::isfinite(p.position.z))return BT::NodeStatus::FAILURE;
      }
      auto transform=[](const geometry_msgs::msg::Pose &p){Eigen::Isometry3d t=Eigen::Isometry3d::Identity();Eigen::Quaterniond q(p.orientation.w,p.orientation.x,p.orientation.y,p.orientation.z);t.linear()=q.normalized().toRotationMatrix();t.translation()=Eigen::Vector3d(p.position.x,p.position.y,p.position.z);return t;};
      const Eigen::Isometry3d relative=transform(held.object.pose)*transform(held.object.primitive_poses.front());Eigen::Quaterniond q(relative.linear());
      cylinder_pose.position.x=relative.translation().x();cylinder_pose.position.y=relative.translation().y();cylinder_pose.position.z=relative.translation().z();cylinder_pose.orientation.x=q.x();cylinder_pose.orientation.y=q.y();cylinder_pose.orientation.z=q.z();cylinder_pose.orientation.w=q.w();
    }
    geometry_msgs::msg::PoseStamped observed;const bool observed_input=getInput("observed_pose",observed).has_value();const double supported=getInput<double>("supported_center_z").value();
    if(observed_input||supported>=0.){
      GetPositionFK::Request request;
      request.header.frame_id = observed_input ? observed.header.frame_id : "base_footprint";
      request.fk_link_names = {attached_link};
      request.robot_state.is_diff = true;
      request.robot_state.joint_state = measured_js;
      auto response = readMeasuredForwardKinematics(node_, scene_reader, request, "payload_top_contact_fk");
      if (!response || response->error_code.val != 1 || response->pose_stamped.size() != 1) {
        reportFailure(config().blackboard, "Unable to validate top attachment FK", step_idx);
        return BT::NodeStatus::FAILURE;
      }
      const auto &p=response->pose_stamped.front().pose;Eigen::Isometry3d tool=Eigen::Isometry3d::Identity();tool.translation()=Eigen::Vector3d(p.position.x,p.position.y,p.position.z);tool.linear()=Eigen::Quaterniond(p.orientation.w,p.orientation.x,p.orientation.y,p.orientation.z).normalized().toRotationMatrix();
      if(observed_input){const auto &p=observed.pose;Eigen::Isometry3d object=Eigen::Isometry3d::Identity();object.translation()=Eigen::Vector3d(p.position.x,p.position.y,p.position.z);object.linear()=Eigen::Quaterniond(p.orientation.w,p.orientation.x,p.orientation.y,p.orientation.z).normalized().toRotationMatrix();auto rel=Eigen::Isometry3d(tool.inverse()*object);Eigen::Quaterniond q(rel.linear());cylinder_pose.position.x=rel.translation().x();cylinder_pose.position.z=rel.translation().z();cylinder_pose.orientation.x=q.x();cylinder_pose.orientation.y=q.y();cylinder_pose.orientation.z=q.z();cylinder_pose.orientation.w=q.w();}
      else{Eigen::Vector3d rel(cylinder_pose.position.x,grip_y,cylinder_pose.position.z);double delta=(supported-(tool*rel).z())/tool.linear()(2,2);if(std::abs(tool.linear()(2,2))<.99||!std::isfinite(delta)||std::abs(delta)>.020)return BT::NodeStatus::FAILURE;cylinder_pose.position.z+=delta;}
    }
    cylinder_pose.position.y=grip_y;
    if(std::abs(cylinder_pose.position.x)>.020||std::abs(cylinder_pose.position.z-height)>.020)return BT::NodeStatus::FAILURE;
    RCLCPP_INFO(node_->get_logger(),"Top payload model: initial observation/FK or preserved relative transform plus measured finger centre; no simulator pose input");
  }

  const std::string parts=node_->get_parameter_or<std::string>("kitchen_collision_parts_json","");
  if(spec.enabled&&!parts.empty()){
    if(top)return BT::NodeStatus::FAILURE;auto geometry=nlohmann::json::parse(parts);if(!geometry.is_array()||geometry.empty()||geometry.size()>16)return BT::NodeStatus::FAILURE;
    collision_object.pose=cylinder_pose;collision_object.subframe_names={"class_origin"};geometry_msgs::msg::Pose origin;origin.orientation.w=1.;collision_object.subframe_poses={origin};double covered=0.;
    for(const auto &part:geometry){if(part.at("kind")=="box"){double h=part.at("height"),w=part.at("width"),d=part.at("depth"),bottom=part.at("bottom");if(spec.shape!="box"||geometry.size()!=1||bottom!=0.||std::abs(h-spec.height)>1e-8||std::abs(w-spec.width)>1e-8||std::abs(d-spec.depth)>1e-8)return BT::NodeStatus::FAILURE;collision_object.primitives.push_back(kitchenPrimitive(spec));geometry_msgs::msg::Pose local;local.orientation.w=1.;collision_object.primitive_poses.push_back(local);covered=h;continue;}double bottom=part.at("bottom"),h=part.at("height"),r=part.at("radius");if(part.at("kind")!="cylinder"||!std::isfinite(bottom)||!std::isfinite(h)||!std::isfinite(r)||h<=0.||r<=0.||r>spec.radius+1e-9||std::abs(bottom-covered)>1e-8||bottom+h>spec.height+1e-8)return BT::NodeStatus::FAILURE;
      shape_msgs::msg::SolidPrimitive shape;shape.type=shape.CYLINDER;shape.dimensions={h,r};geometry_msgs::msg::Pose local;local.position.z=bottom+h/2.-spec.height/2.;local.orientation.w=1.;collision_object.primitives.push_back(shape);collision_object.primitive_poses.push_back(local);covered=bottom+h;
    }
    if(std::abs(covered-spec.height)>1e-8)return BT::NodeStatus::FAILURE;
    RCLCPP_INFO(node_->get_logger(),"Short payload uses %zu registry/SDF-matched collision parts and explicit class_origin; physical geometry and uncertainty margins unchanged",collision_object.primitives.size());
  }else{collision_object.primitives.push_back(primitive);collision_object.primitive_poses.push_back(cylinder_pose);}
  collision_object.operation = moveit_msgs::msg::CollisionObject::ADD;

  // 2. Wrap it inside an AttachedCollisionObject message
  moveit_msgs::msg::AttachedCollisionObject attached_object;
  attached_object.link_name = attached_link;
  attached_object.object = collision_object;
  // Touch links allow fingers/wrist to touch the object without triggering collision faults
  attached_object.touch_links = {"finger_left", "finger_right", attached_link, "ur5e_flange"};
  if(!getInput<bool>("strict_touch_links").value())attached_object.touch_links.push_back("ur5e_wrist_3_link");

  moveit_msgs::msg::PlanningScene attachment_update;
  attachment_update.robot_state.attached_collision_objects.push_back(attached_object);
  if (!applyPlanningSceneOnce(node_, scene_reader, attachment_update, "Attach payload")) {
    reportFailure(config().blackboard, "Attached payload scene update not confirmed", step_idx);
    return BT::NodeStatus::FAILURE;
  }

  if(spec.enabled){
    const auto scene = read_scene("payload_target_acm_read",
      moveit_msgs::msg::PlanningSceneComponents::ALLOWED_COLLISION_MATRIX, 2, std::chrono::seconds(4));
    if (!scene) {
      return BT::NodeStatus::FAILURE;
    }
    auto matrix = scene->allowed_collision_matrix;
    auto target=std::find(matrix.entry_names.begin(),matrix.entry_names.end(),object_id);if(target!=matrix.entry_names.end())for(auto link:{"finger_left","finger_right"}){auto finger=std::find(matrix.entry_names.begin(),matrix.entry_names.end(),link);if(finger!=matrix.entry_names.end()){size_t a=target-matrix.entry_names.begin(),b=finger-matrix.entry_names.begin();matrix.entry_values[a].enabled[b]=false;matrix.entry_values[b].enabled[a]=false;}}
    moveit_msgs::msg::PlanningScene update;
    update.allowed_collision_matrix=matrix;
    if (!applyPlanningSceneOnce(node_, scene_reader, update, "Reset target collision matrix")) {
      reportFailure(config().blackboard, "Payload collision matrix update not confirmed", step_idx);
      return BT::NodeStatus::FAILURE;
    }
  }
  RCLCPP_INFO(node_->get_logger(), "AttachPayloadAction: Successfully attached payload.");
  return BT::NodeStatus::SUCCESS;
}

// --- DetachPayloadAction ---

DetachPayloadAction::DetachPayloadAction(const std::string & name, const BT::NodeConfig & config)
: BT::SyncActionNode(name, config)
{
  node_ = config.blackboard->get<rclcpp::Node::SharedPtr>("node");
  if (!node_) {
    throw std::runtime_error("DetachPayloadAction: Could not find 'node' on blackboard");
  }
}

BT::PortsList DetachPayloadAction::providedPorts()
{
  return {
    BT::InputPort<std::string>("object_id", std::string("target_payload"),
        "ID of the payload object"),
    BT::InputPort<std::string>("attached_link", std::string("ur5e_tool0"),
        "Robot link the payload is attached to"),
    BT::InputPort<bool>("keep_world",false,"Stage3 keep released payload for retreat collision checking"),
    BT::InputPort<std::string>("phase"),
    BT::InputPort<std::string>("step"),
    BT::InputPort<int>("step_index")
  };
}

BT::NodeStatus DetachPayloadAction::tick()
{
  std::string phase = "UNKNOWN_PHASE";
  std::string step = "UNKNOWN_STEP";
  int step_idx = 0;
  getInput("phase", phase);
  getInput("step", step);
  getInput("step_index", step_idx);

  updateBlackboardFeedback(config().blackboard, phase, step, step_idx);

  std::string object_id;
  std::string attached_link;
  getInput("object_id", object_id);
  if(object_id=="target_payload")object_id=payloadId(node_);
  getInput("attached_link", attached_link);

  RCLCPP_INFO(node_->get_logger(),
      "DetachPayloadAction: Detaching and removing '%s' from link '%s'",
    object_id.c_str(), attached_link.c_str());

  const bool keep_world = getInput<bool>("keep_world").value();
  std::shared_ptr<PlanningSceneReader> scene_reader;
  (void)config().blackboard->get("scene_reader", scene_reader);
  auto read_scene = [&](const char * stage, const char * filename)
    -> std::optional<moveit_msgs::msg::PlanningScene>
  {
    try {
      auto scene = readPlanningScene(node_, scene_reader, stage, 1023, 2);
      if (!scene) {
        throw std::runtime_error("scene response unavailable after two bounded reads");
      }
      if (const char * path = std::getenv("GRASP_EVIDENCE")) {
        std::filesystem::path folder = std::filesystem::weakly_canonical(path);
        if (!isWorkspaceEvidencePath(folder)) {
          throw std::runtime_error("evidence path outside workspace");
        }
        std::ofstream(folder / filename) << rosidl_generator_traits::to_yaml(*scene);
      }
      return scene;
    } catch (const std::exception & error) {
      reportFailure(config().blackboard,
        std::string("Detach payload ") + stage + " scene read failed: " + error.what(), step_idx);
      return std::nullopt;
    }
  };
  if (keep_world && !read_scene("detach_before_update", "detach_before.yaml")) {
    return BT::NodeStatus::FAILURE;
  }

  // 1. Create message to detach the object
  moveit_msgs::msg::AttachedCollisionObject detach_object;
  detach_object.link_name = attached_link;
  detach_object.object.id = object_id;
  detach_object.object.operation = moveit_msgs::msg::CollisionObject::REMOVE;

  moveit_msgs::msg::PlanningScene detach_update;
  detach_update.robot_state.attached_collision_objects.push_back(detach_object);
  if (!applyPlanningSceneOnce(node_, scene_reader, detach_update, "Detach payload")) {
    reportFailure(config().blackboard, "Detached payload scene update not confirmed", step_idx);
    return BT::NodeStatus::FAILURE;
  }

  if (keep_world) {
    auto scene_result = read_scene("detach_after_update", "detach_after.yaml");
    if (!scene_result) {
      return BT::NodeStatus::FAILURE;
    }
    const auto & scene = *scene_result;
    int attached=0,world=0;
    for(const auto &x:scene.robot_state.attached_collision_objects)if(x.object.id==object_id)++attached;
    for(const auto &x:scene.world.collision_objects)if(x.id==object_id)++world;
    if(attached||world!=1){reportFailure(config().blackboard,"Released scene not synchronized",step_idx);return BT::NodeStatus::FAILURE;}
    GetStateValidity::Request request;
    request.robot_state = scene.robot_state;
    request.robot_state.is_diff = true;
    auto validity = checkSceneStateValidity(node_, scene_reader, request, "released_state_validity");
    if (!validity) {
      reportFailure(config().blackboard, "Released current-state validity response unavailable", step_idx);
      return BT::NodeStatus::FAILURE;
    }
    if(!validity->valid){for(auto &c:validity->contacts)RCLCPP_ERROR(node_->get_logger(),"Released current-state collision %s / %s depth %.6f",c.contact_body_1.c_str(),c.contact_body_2.c_str(),c.depth);reportFailure(config().blackboard,"Released current state is colliding",step_idx);return BT::NodeStatus::FAILURE;}
    RCLCPP_INFO(node_->get_logger(),"Stage3 released scene verified: attached=0 world=1 actual open state collision-free; no ACM changes");return BT::NodeStatus::SUCCESS;
  }

  // 2. Create message to remove object completely from world planning scene
  moveit_msgs::msg::CollisionObject remove_object;
  remove_object.id = object_id;
  remove_object.operation = moveit_msgs::msg::CollisionObject::REMOVE;

  moveit_msgs::msg::PlanningScene removal_update;
  removal_update.world.collision_objects.push_back(remove_object);
  if (!applyPlanningSceneOnce(node_, scene_reader, removal_update, "Remove payload from scene")) {
    reportFailure(config().blackboard, "Payload removal from planning scene not confirmed", step_idx);
    return BT::NodeStatus::FAILURE;
  }

  RCLCPP_INFO(node_->get_logger(),
      "DetachPayloadAction: Successfully detached and removed payload.");
  return BT::NodeStatus::SUCCESS;
}

}  // namespace pick_place_orchestrator
