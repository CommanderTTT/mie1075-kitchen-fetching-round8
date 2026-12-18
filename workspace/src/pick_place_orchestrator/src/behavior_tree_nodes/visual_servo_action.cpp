#include "pick_place_orchestrator/tree_callback_lifetime.hpp"
#include "pick_place_orchestrator/behavior_tree_nodes.hpp"
#include <cv_bridge/cv_bridge.hpp>
#include <sensor_msgs/image_encodings.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <opencv2/opencv.hpp>
#include <tf2_ros/transform_listener.h>
#include <tf2_ros/buffer.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <moveit_msgs/msg/robot_trajectory.hpp>
#include <cmath>
#include <algorithm>
#include <geometry_msgs/msg/twist.hpp>

namespace pick_place_orchestrator
{

enum class VisualServoState
{
  WAITING_FOR_IMAGES,
  MOVING
};

struct VisualServoPrivate
{
  VisualServoState state{VisualServoState::WAITING_FOR_IMAGES};
  int current_iteration{0};
  int max_iterations{3};
  double servo_threshold{0.01};
  bool dock_base{false};
  int dock_aligned{0};
  rclcpp::Time dock_start{0, 0, RCL_ROS_TIME};
  rclcpp::Time dock_detection{0, 0, RCL_ROS_TIME};
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr dock_command;

  std::shared_ptr<tf2_ros::Buffer> tf_buffer;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener;

  // Fix 5: subscriptions live for the node's lifetime (created in constructor)
  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr image_sub;
  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr depth_sub;
  rclcpp::Subscription<sensor_msgs::msg::CameraInfo>::SharedPtr info_sub;

  sensor_msgs::msg::Image::SharedPtr latest_color;
  sensor_msgs::msg::Image::SharedPtr latest_depth;
  sensor_msgs::msg::CameraInfo::SharedPtr latest_info;
};

VisualServoAction::VisualServoAction(const std::string & name, const BT::NodeConfig & config)
: BT::StatefulActionNode(name, config)
{
  node_ = config.blackboard->get<rclcpp::Node::SharedPtr>("node");
  if (!node_) {
    throw std::runtime_error("VisualServoAction: Could not find 'node' on blackboard");
  }

  move_group_ = std::make_shared<moveit::planning_interface::MoveGroupInterface>(node_,
      "robot_arm");
  // Subscribe before navigation/approach so the first pose query cannot use
  // the model's default joint values while joint feedback is still arriving.
  move_group_->startStateMonitor();

  // Fix 5: d_ is now an instance member (not static). Subscriptions are created once here
  // in the constructor and persist for the lifetime of this BT node instance.
  d_ = std::make_shared<VisualServoPrivate>();
  getInput("dock_base", d_->dock_base);
  const std::string camera = "/wrist_camera";
  if (d_->dock_base) {
    d_->dock_command = node_->create_publisher<geometry_msgs::msg::Twist>("/cmd_vel", 10);
  }
  d_->tf_buffer = std::make_shared<tf2_ros::Buffer>(node_->get_clock());
  d_->tf_listener = std::make_shared<tf2_ros::TransformListener>(*(d_->tf_buffer));

  d_->image_sub = node_->create_subscription<sensor_msgs::msg::Image>(
    camera + "/image", 10,
    treeCallback<const sensor_msgs::msg::Image::SharedPtr>(this->config().blackboard,[this](const sensor_msgs::msg::Image::SharedPtr msg) {
      std::atomic_store(&d_->latest_color, msg);
    }));

  d_->depth_sub = node_->create_subscription<sensor_msgs::msg::Image>(
    camera + "/depth_image", 10,
    treeCallback<const sensor_msgs::msg::Image::SharedPtr>(this->config().blackboard,[this](const sensor_msgs::msg::Image::SharedPtr msg) {
      std::atomic_store(&d_->latest_depth, msg);
    }));

  d_->info_sub = node_->create_subscription<sensor_msgs::msg::CameraInfo>(
    camera + "/camera_info", 10,
    treeCallback<const sensor_msgs::msg::CameraInfo::SharedPtr>(this->config().blackboard,[this](const sensor_msgs::msg::CameraInfo::SharedPtr msg) {
      std::atomic_store(&d_->latest_info, msg);
    }));
}

BT::PortsList VisualServoAction::providedPorts()
{
  return {
    BT::InputPort<geometry_msgs::msg::PoseStamped>("target_pose"),
    BT::InputPort<double>("x_offset"),
    BT::InputPort<double>("z_offset"),
    BT::InputPort<double>("servo_threshold"),
    BT::InputPort<int>("max_iterations"),
    BT::InputPort<bool>("dock_base", false, "Refine base distance from the compact camera pose"),
    BT::InputPort<std::string>("phase"),
    BT::InputPort<std::string>("step"),
    BT::InputPort<int>("step_index"),
    // Servo writes the corrected arm pose here so MoveArm can descend/advance from it
    BT::OutputPort<geometry_msgs::msg::PoseStamped>("corrected_pose")
  };
}

BT::NodeStatus VisualServoAction::onStart()
{
  started_ = false;
  d_->dock_start = node_->now();
  d_->dock_detection = rclcpp::Time(0, 0, RCL_ROS_TIME);
  d_->dock_aligned = 0;

  bool bypass = false;
  if (!node_->has_parameter("bypass_visual_servo")) {
    node_->declare_parameter<bool>("bypass_visual_servo", false);
  }
  node_->get_parameter("bypass_visual_servo", bypass);

  if (bypass) {
    RCLCPP_INFO(node_->get_logger(),
        "VisualServo: bypass_visual_servo is true. Skipping visual servoing.");
    geometry_msgs::msg::PoseStamped target_pose;
    if (getInput("target_pose", target_pose)) {
      setOutput("corrected_pose", target_pose);
    }
    return BT::NodeStatus::SUCCESS;
  }

  // Fix 5: reset state only — do NOT recreate subscriptions
  d_->state = VisualServoState::WAITING_FOR_IMAGES;
  d_->current_iteration = 0;
  std::atomic_store(&d_->latest_color, sensor_msgs::msg::Image::SharedPtr{});
  std::atomic_store(&d_->latest_depth, sensor_msgs::msg::Image::SharedPtr{});
  std::atomic_store(&d_->latest_info, sensor_msgs::msg::CameraInfo::SharedPtr{});

  d_->servo_threshold = 0.01;
  d_->max_iterations = 3;
  getInput("servo_threshold", d_->servo_threshold);
  getInput("max_iterations", d_->max_iterations);

  std::string phase = "UNKNOWN_PHASE";
  std::string step = "UNKNOWN_STEP";
  step_idx_ = 0;
  getInput("phase", phase);
  getInput("step", step);
  getInput("step_index", step_idx_);

  updateBlackboardFeedback(config().blackboard, phase, step, step_idx_);

  RCLCPP_INFO(node_->get_logger(), "VisualServo: Started. Max iterations: %d, threshold: %f m",
    d_->max_iterations, d_->servo_threshold);

  return BT::NodeStatus::RUNNING;
}

BT::NodeStatus VisualServoAction::onRunning()
{
  const auto color = std::atomic_load(&d_->latest_color);
  const auto depth = std::atomic_load(&d_->latest_depth);
  const auto info = std::atomic_load(&d_->latest_info);
  if (d_->dock_base &&
    ((node_->now() - d_->dock_detection).seconds() > 0.25 ||
    (color && depth && info))) {
    // Briefly hold between frames; stop on stale vision or before processing
    // a new frame so any detection/transform failure leaves the base stopped.
    d_->dock_command->publish(geometry_msgs::msg::Twist());
  }
  if ((node_->now() - d_->dock_start).seconds() > 40.0) {
    if (d_->dock_command) {d_->dock_command->publish(geometry_msgs::msg::Twist());}
    if (started_) {move_group_->stop();}
    reportFailure(config().blackboard, "Visual alignment timed out", step_idx_);
    return BT::NodeStatus::FAILURE;
  }
  if (d_->state == VisualServoState::MOVING) {
    if (!started_) {
      return BT::NodeStatus::RUNNING;
    }

    auto status = future_.wait_for(std::chrono::milliseconds(0));
    if (status == std::future_status::ready) {
      auto result = future_.get();
      if (result == moveit::core::MoveItErrorCode::SUCCESS) {
        RCLCPP_INFO(node_->get_logger(), "VisualServo: Move completed. Waiting for new images.");
        std::atomic_store(&d_->latest_color, sensor_msgs::msg::Image::SharedPtr{});
        std::atomic_store(&d_->latest_depth, sensor_msgs::msg::Image::SharedPtr{});
        d_->state = VisualServoState::WAITING_FOR_IMAGES;
        started_ = false;
      } else {
        reportFailure(config().blackboard,
          "VisualServo: MoveGroup failed with code: " + std::to_string(result.val), step_idx_);
        return BT::NodeStatus::FAILURE;
      }
    }
    return BT::NodeStatus::RUNNING;
  }

  // ── WAITING_FOR_IMAGES ────────────────────────────────────────────────────
  if (!color || !depth || !info) {
    return BT::NodeStatus::RUNNING;
  }
  if (color->header.stamp != depth->header.stamp) {
    return BT::NodeStatus::RUNNING;
  }

  RCLCPP_INFO(node_->get_logger(), "VisualServo: Images received. Processing iteration %d/%d...",
    d_->current_iteration, d_->max_iterations);

  // ── Convert colour image ──────────────────────────────────────────────────
  cv_bridge::CvImagePtr cv_ptr;
  try {
    cv_ptr = cv_bridge::toCvCopy(color, sensor_msgs::image_encodings::BGR8);
  } catch (cv_bridge::Exception & e) {
    RCLCPP_ERROR(node_->get_logger(), "VisualServo: cv_bridge colour exception: %s", e.what());
    return BT::NodeStatus::FAILURE;
  }

  // ── HSV mask for yellow cylinder ─────────────────────────────────────────
  cv::Mat hsv;
  cv::cvtColor(cv_ptr->image, hsv, cv::COLOR_BGR2HSV);
  cv::Mat mask;
  cv::inRange(hsv, cv::Scalar(15, 80, 50), cv::Scalar(40, 255, 255), mask);

  std::vector<std::vector<cv::Point>> contours;
  cv::findContours(mask, contours, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_SIMPLE);

  if (contours.empty()) {
    cv::imwrite(
        "/tmp/wrist_camera_view.png",
        cv_ptr->image);
    RCLCPP_WARN(node_->get_logger(),
        "VisualServo: No yellow contours found! Saved image to wrist_camera_view.png");
    std::atomic_store(&d_->latest_color, sensor_msgs::msg::Image::SharedPtr{});
    return BT::NodeStatus::RUNNING;
  }

  // Largest contour
  double max_area = 0.0;
  int largest_idx = -1;
  for (size_t i = 0; i < contours.size(); ++i) {
    double area = cv::contourArea(contours[i]);
    if (area > max_area) {max_area = area; largest_idx = static_cast<int>(i);}
  }

  if (largest_idx == -1 || max_area < 200.0) {
    RCLCPP_WARN(node_->get_logger(), "VisualServo: Largest contour area too small: %f", max_area);
    std::atomic_store(&d_->latest_color, sensor_msgs::msg::Image::SharedPtr{});
    return BT::NodeStatus::RUNNING;
  }

  // Centroid
  cv::Moments m = cv::moments(contours[largest_idx]);
  if (m.m00 == 0) {
    RCLCPP_WARN(node_->get_logger(), "VisualServo: Zero moments");
    return BT::NodeStatus::FAILURE;
  }
  double cx = m.m10 / m.m00;
  double cy = m.m01 / m.m00;

  // ── Convert depth image ───────────────────────────────────────────────────
  cv_bridge::CvImagePtr depth_ptr;
  try {
    depth_ptr = cv_bridge::toCvCopy(depth, sensor_msgs::image_encodings::TYPE_32FC1);
  } catch (cv_bridge::Exception & e) {
    try {
      depth_ptr = cv_bridge::toCvCopy(depth, depth->encoding);
    } catch (cv_bridge::Exception & e2) {
      RCLCPP_ERROR(node_->get_logger(), "VisualServo: cv_bridge depth exception: %s", e2.what());
      return BT::NodeStatus::FAILURE;
    }
  }

  cv::Mat depth_img = depth_ptr->image;
  if (depth_img.size() != mask.size()) {
    reportFailure(config().blackboard, "RGB and depth image sizes differ", step_idx_);
    return BT::NodeStatus::FAILURE;
  }
  // A contour centroid can lie in a gripper occlusion or background hole.
  // Use registered yellow pixels, excluding silhouette boundaries, instead.
  cv::Mat interior;
  cv::erode(mask, interior, cv::Mat::ones(3, 3, CV_8U));
  std::vector<float> depths;
  const float max_depth = d_->dock_base ? 2.0f : 0.60f;
  for (int y = 0; y < depth_img.rows; ++y) {
    for (int x = 0; x < depth_img.cols; ++x) {
      if (!interior.at<uint8_t>(y, x)) {continue;}
      float value = 0.0f;
      if (depth_img.type() == CV_32FC1) {
        value = depth_img.at<float>(y, x);
      } else if (depth_img.type() == CV_16UC1) {
        value = depth_img.at<uint16_t>(y, x) * 0.001f;
      }
      if (std::isfinite(value) && value > 0.1f && value < max_depth) {
        depths.push_back(value);
      }
    }
  }
  if (depths.size() < 20) {
    std::atomic_store(&d_->latest_color, sensor_msgs::msg::Image::SharedPtr{});
    std::atomic_store(&d_->latest_depth, sensor_msgs::msg::Image::SharedPtr{});
    return BT::NodeStatus::RUNNING;
  }
  auto middle = depths.begin() + depths.size() / 2;
  std::nth_element(depths.begin(), middle, depths.end());
  const float depth_val = *middle;

  // ── Intrinsics ────────────────────────────────────────────────────────────
  double fx = info->k[0];
  double fy = info->k[4];
  double cx_info = info->k[2];
  double cy_info = info->k[5];

  if (fx == 0.0 || fy == 0.0) {
    fx = fy = (depth_img.cols / 2.0) / std::tan(1.50098 / 2.0);
    cx_info = depth_img.cols / 2.0;
    cy_info = depth_img.rows / 2.0;
  }

  // Fix 4: read frame_id from camera_info
  std::string camera_frame = info->header.frame_id;
  if (camera_frame.empty()) {
    camera_frame = "wrist_camera_link";
  }

  // Construct the optical frame name dynamically (pixel u,v and intrinsics are defined in the optical frame)
  std::string optical_frame = camera_frame;
  if (optical_frame.size() > 5 && optical_frame.substr(optical_frame.size() - 5) == "_link") {
    optical_frame = optical_frame.substr(0, optical_frame.size() - 5) + "_depth_optical_frame";
  } else if (optical_frame.find("optical") == std::string::npos) {
    optical_frame = optical_frame + "_depth_optical_frame";
  }


  // Calculate the 3D position of the object in the camera optical frame.
  // Add 0.03 m (cylinder radius) along the optical Z axis (look direction) to target the center.
  geometry_msgs::msg::PointStamped obj_cam;
  obj_cam.header.frame_id = optical_frame;
  obj_cam.header.stamp = rclcpp::Time(0);
  obj_cam.point.x = (cx - cx_info) * depth_val / fx;
  obj_cam.point.y = (cy - cy_info) * depth_val / fy;
  obj_cam.point.z = depth_val + 0.03;

  // Transform object 3D position into the planning frame
  geometry_msgs::msg::PointStamped obj_planning;
  try {
    obj_planning = d_->tf_buffer->transform(obj_cam, move_group_->getPlanningFrame());
  } catch (const tf2::TransformException & ex) {
    RCLCPP_ERROR(node_->get_logger(), "VisualServo TF object transform exception: %s", ex.what());
    return BT::NodeStatus::FAILURE;
  }

  if (d_->dock_base) {
    // Dock in the live robot frame: map localization error must not consume
    // the arm's reach margin. The arm is stowed and Nav2 has finished its goal.
    const double bearing = std::atan2(obj_planning.point.y, obj_planning.point.x);
    const double range = std::hypot(obj_planning.point.x, obj_planning.point.y);
    d_->dock_detection = node_->now();
    RCLCPP_INFO_THROTTLE(node_->get_logger(), *node_->get_clock(), 1000,
        "VisualServo: Docking range=%.3f m, bearing=%.3f rad", range, bearing);
    geometry_msgs::msg::Twist command;
    const bool aligned = std::abs(range - 0.82) < 0.008 && std::abs(bearing) < 0.015;
    d_->dock_aligned = aligned ? d_->dock_aligned + 1 : 0;
    if (!aligned) {
      command.angular.z = std::clamp(1.0 * bearing, -0.15, 0.15);
      if (std::abs(bearing) < 0.10) {
        command.linear.x = std::clamp(0.5 * (range - 0.82), -0.03, 0.04);
      }
    }
    d_->dock_command->publish(command);
    if (d_->dock_aligned < 3) {
      std::atomic_store(&d_->latest_color, sensor_msgs::msg::Image::SharedPtr{});
      std::atomic_store(&d_->latest_depth, sensor_msgs::msg::Image::SharedPtr{});
      return BT::NodeStatus::RUNNING;
    }
    geometry_msgs::msg::PoseStamped observed, corrected;
    observed.header.frame_id = move_group_->getPlanningFrame();
    observed.pose.position = obj_planning.point;
    observed.pose.orientation.w = 1.0;
    geometry_msgs::msg::PoseStamped nominal;
    getInput("target_pose", nominal);
    try {
      d_->tf_buffer->transform(observed, corrected, nominal.header.frame_id,
          tf2::durationFromSec(0.5));
    } catch (const tf2::TransformException & ex) {
      RCLCPP_ERROR(node_->get_logger(), "Visual docking target transform failed: %s", ex.what());
      return BT::NodeStatus::FAILURE;
    }
    // A close cylinder can be vertically clipped by the camera. Its visible
    // silhouette centroid is not its center height; retain the known table/object Z.
    corrected.pose.position.z = nominal.pose.position.z;
    setOutput("corrected_pose", corrected);
    const auto base_tf = d_->tf_buffer->lookupTransform(
        nominal.header.frame_id, move_group_->getPlanningFrame(), tf2::TimePointZero);
    geometry_msgs::msg::PoseStamped parked;
    parked.header = base_tf.header;
    parked.pose.position.x = base_tf.transform.translation.x;
    parked.pose.position.y = base_tf.transform.translation.y;
    parked.pose.orientation = base_tf.transform.rotation;
    config().blackboard->set("optimized_pick_base_pose", parked);
    RCLCPP_INFO(node_->get_logger(),
        "VisualServo: Base docked at measured range %.3f m; target (%.3f, %.3f, %.3f) in %s",
        range,
        corrected.pose.position.x, corrected.pose.position.y, corrected.pose.position.z,
        corrected.header.frame_id.c_str());
    return BT::NodeStatus::SUCCESS;
  }

  // Read approach offsets from input ports
  double x_offset = 0.0;
  double z_offset = 0.0;
  getInput("x_offset", x_offset);
  getInput("z_offset", z_offset);

  // Get current pose of the gripper flange (ur5e_tool0)
  geometry_msgs::msg::PoseStamped current_pose = move_group_->getCurrentPose("ur5e_tool0");
  geometry_msgs::msg::Pose target_pose = current_pose.pose;

  // Calculate approach direction directly from the current gripper orientation (in planning frame)
  // to avoid gimbal lock singularities associated with RPY yaw at 90 deg pitch.
  tf2::Quaternion q;
  tf2::fromMsg(current_pose.pose.orientation, q);
  tf2::Vector3 approach_dir = tf2::quatRotate(q, tf2::Vector3(0, 0, 1));
  double yaw = std::atan2(approach_dir.y(), approach_dir.x());

  RCLCPP_INFO(node_->get_logger(),
    "VisualServo: Detected object at [%.3f, %.3f, %.3f], approach_dir=[%.3f, %.3f, %.3f]",
    obj_planning.point.x, obj_planning.point.y, obj_planning.point.z,
    approach_dir.x(), approach_dir.y(), approach_dir.z());

  // Calculate the target standoff pose: align XY with object, but MAINTAIN current Z height
  // approach_dir.z ≈ 0 (gripper horizontal), so using it causes upward drift as camera sees object higher in frame
  target_pose.position.x = obj_planning.point.x - x_offset * approach_dir.x();
  target_pose.position.y = obj_planning.point.y - x_offset * approach_dir.y();
  target_pose.position.z = current_pose.pose.position.z;  // KEEP CURRENT Z - no vertical motion during servo!

  // Calculate alignment error relative to the standoff pose in 3D
  double error = std::sqrt(
    std::pow(current_pose.pose.position.x - target_pose.position.x, 2) +
    std::pow(current_pose.pose.position.y - target_pose.position.y, 2) +
    std::pow(current_pose.pose.position.z - target_pose.position.z, 2));

  RCLCPP_INFO(node_->get_logger(),
    "VisualServo: Target object 3D pos=[%f, %f, %f] (yaw: %f) → Standoff target=[%f, %f, %f] → current gripper=[%f, %f, %f]",
    obj_planning.point.x, obj_planning.point.y, obj_planning.point.z, yaw,
    target_pose.position.x, target_pose.position.y, target_pose.position.z,
    current_pose.pose.position.x, current_pose.pose.position.y, current_pose.pose.position.z);
  RCLCPP_INFO(node_->get_logger(),
    "VisualServo: 3D alignment error = %f m (frame: %s)",
    error, move_group_->getPlanningFrame().c_str());

  if (error < d_->servo_threshold) {
    RCLCPP_INFO(node_->get_logger(),
      "VisualServo: Aligned! error (%f) < threshold (%f)", error, d_->servo_threshold);

    // Read the input target_pose to get the desired Z height
    geometry_msgs::msg::PoseStamped input_target_pose;
    getInput("target_pose", input_target_pose);

    // Output corrected pose: detected XY position, and the detected OBJECT Z position for height
    geometry_msgs::msg::PoseStamped corrected_base;
    corrected_base.header.frame_id = move_group_->getPlanningFrame();
    corrected_base.header.stamp = node_->now();
    corrected_base.pose.position.x = obj_planning.point.x;
    corrected_base.pose.position.y = obj_planning.point.y;
    corrected_base.pose.position.z = current_pose.pose.position.z;
    corrected_base.pose.orientation = current_pose.pose.orientation;

    geometry_msgs::msg::PoseStamped corrected_map;
    try {
      d_->tf_buffer->transform(corrected_base, corrected_map, "map", tf2::durationFromSec(0.5));
      RCLCPP_INFO(node_->get_logger(),
        "VisualServo: Outputting corrected_pose in map frame: x=%.3f, y=%.3f, z=%.3f (detected object position)",
        corrected_map.pose.position.x, corrected_map.pose.position.y,
          corrected_map.pose.position.z);
      setOutput("corrected_pose", corrected_map);
    } catch (tf2::TransformException & ex) {
      RCLCPP_WARN(node_->get_logger(),
          "VisualServo: TF transform failed: %s. Using base_footprint frame.", ex.what());
      setOutput("corrected_pose", corrected_base);
    }
    return BT::NodeStatus::SUCCESS;
  }

  if (d_->current_iteration >= d_->max_iterations) {
    RCLCPP_WARN(node_->get_logger(),
      "VisualServo: Max iterations reached. Writing best-effort corrected pose.");

    // Output corrected pose: object XY position but CURRENT gripper Z
    geometry_msgs::msg::PoseStamped corrected_base;
    corrected_base.header.frame_id = move_group_->getPlanningFrame();
    corrected_base.header.stamp = node_->now();
    corrected_base.pose.position.x = obj_planning.point.x;
    corrected_base.pose.position.y = obj_planning.point.y;
    corrected_base.pose.position.z = current_pose.pose.position.z;  // Keep current Z!
    corrected_base.pose.orientation = current_pose.pose.orientation;

    geometry_msgs::msg::PoseStamped corrected_map;
    try {
      d_->tf_buffer->transform(corrected_base, corrected_map, "map", tf2::durationFromSec(0.5));
      RCLCPP_INFO(node_->get_logger(),
        "VisualServo: Outputting best-effort corrected_pose in map frame: x=%.3f, y=%.3f, z=%.3f (maintained current Z)",
        corrected_map.pose.position.x, corrected_map.pose.position.y,
          corrected_map.pose.position.z);
      setOutput("corrected_pose", corrected_map);
    } catch (tf2::TransformException & ex) {
      RCLCPP_WARN(node_->get_logger(),
          "VisualServo: TF transform failed: %s. Using base_footprint frame.", ex.what());
      setOutput("corrected_pose", corrected_base);
    }
    return BT::NodeStatus::SUCCESS;
  }

  // Clamp the correction step magnitude to max 15 cm to prevent large unexpected motions
  double dx = target_pose.position.x - current_pose.pose.position.x;
  double dy = target_pose.position.y - current_pose.pose.position.y;
  double dz = target_pose.position.z - current_pose.pose.position.z;
  double dist = std::sqrt(dx * dx + dy * dy + dz * dz);
  if (dist > 0.15) {
    dx = (dx / dist) * 0.15;
    dy = (dy / dist) * 0.15;
    dz = (dz / dist) * 0.15;
    target_pose.position.x = current_pose.pose.position.x + dx;
    target_pose.position.y = current_pose.pose.position.y + dy;
    target_pose.position.z = current_pose.pose.position.z + dz;
  }

  RCLCPP_INFO(node_->get_logger(),
    "VisualServo: Planning Cartesian correction step to target=[%.4f, %.4f, %.4f] (offset: %.4f, %.4f, %.4f)",
    target_pose.position.x, target_pose.position.y, target_pose.position.z, dx, dy, dz);

  std::vector<geometry_msgs::msg::Pose> waypoints;
  waypoints.push_back(target_pose);

  moveit_msgs::msg::RobotTrajectory trajectory;
  const double eef_step = 0.005;   // 5 mm interpolation step
  const double jump_thresh = 1.0;  // Check for joint jumps to avoid flips
  double fraction = move_group_->computeCartesianPath(
    waypoints, eef_step, jump_thresh, trajectory);

  if (fraction < 0.8) {
    // Less than 80% of the path is reachable — skip this iteration
    RCLCPP_WARN(node_->get_logger(),
      "VisualServo: Cartesian path only %.1f%% complete (collision near target). "
      "Skipping this correction (iteration %d/%d). "
      "This can indicate wrong camera orientation or gripper too far from object.",
      fraction * 100.0, d_->current_iteration, d_->max_iterations);
    std::atomic_store(&d_->latest_color, sensor_msgs::msg::Image::SharedPtr{});
    std::atomic_store(&d_->latest_depth, sensor_msgs::msg::Image::SharedPtr{});
    d_->current_iteration++;
    return BT::NodeStatus::RUNNING;
  }

  // Execute the Cartesian plan asynchronously
  moveit::planning_interface::MoveGroupInterface::Plan plan;
  plan.trajectory = trajectory;

  future_ = std::async(std::launch::async, [this, plan]() mutable {
        move_group_->setMaxVelocityScalingFactor(0.15);
        move_group_->setMaxAccelerationScalingFactor(0.15);
        return move_group_->execute(plan);
  });

  started_ = true;
  d_->state = VisualServoState::MOVING;
  d_->current_iteration++;

  return BT::NodeStatus::RUNNING;
}

void VisualServoAction::onHalted()
{
  if (d_->dock_command) {
    d_->dock_command->publish(geometry_msgs::msg::Twist());
  }
  move_group_->stop();
  started_ = false;
  // Fix 5: subscriptions are NOT destroyed here; they live for the node's lifetime.
  // Only reset per-tick data.
  std::atomic_store(&d_->latest_color, sensor_msgs::msg::Image::SharedPtr{});
  std::atomic_store(&d_->latest_depth, sensor_msgs::msg::Image::SharedPtr{});
  std::atomic_store(&d_->latest_info, sensor_msgs::msg::CameraInfo::SharedPtr{});
}

}  // namespace pick_place_orchestrator
