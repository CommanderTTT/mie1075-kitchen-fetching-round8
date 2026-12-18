#include "pick_place_orchestrator/orchestrator_node.hpp"
#include <thread>

namespace pick_place_orchestrator
{

OrchestratorNode::OrchestratorNode(const rclcpp::NodeOptions & options)
: Node("pick_place_orchestrator_node", options)
{
  RCLCPP_INFO(this->get_logger(), "Initializing OrchestratorNode");

  // Declare parameter for Behavior Tree XML path
  bt_xml_path_ = this->declare_parameter<std::string>("bt_xml_path", "");

  this->declare_parameter<bool>("stage3_capture_trajectories",false);
  this->declare_parameter<bool>("verify_native_quintic",false);

  this->declare_parameter<int>("continuous_wrist_flip_sign",1);
  this->declare_parameter<double>("continuous_preplacement_clearance",.02);
  this->declare_parameter<double>("continuous_counter_withdrawal",.18);
  this->declare_parameter<std::string>("continuous_place_planner","PTP");
  this->declare_parameter<bool>("continuous_mode",false);
  this->declare_parameter<bool>("continuous_loaded_profile_required",false);
  this->declare_parameter<double>("continuous_mustard_axial_padding",.005);
  this->declare_parameter<std::vector<double>>("continuous_pickup_dock_pose",std::vector<double>{4.5,3.18,1.5707963267948966});
  this->declare_parameter<std::string>("continuous_support_id","");
  this->declare_parameter<std::vector<double>>("continuous_dock_pose",std::vector<double>{});
  this->declare_parameter<bool>("kitchen_objects_enabled",false);
  this->declare_parameter<std::string>("kitchen_target_class","yellow_cylinder");
  this->declare_parameter<double>("kitchen_payload_height",.4);
  this->declare_parameter<double>("kitchen_payload_radius",.03);
  this->declare_parameter<std::string>("kitchen_payload_shape","cylinder");
  this->declare_parameter<double>("kitchen_payload_width",.05);
  this->declare_parameter<double>("kitchen_grasp_contact_width",0.);
  this->declare_parameter<double>("kitchen_payload_depth",.04);
  this->declare_parameter<double>("kitchen_supported_center",.585);
  this->declare_parameter<double>("kitchen_grasp_height",0.);
  this->declare_parameter<std::string>("kitchen_grasp_style","side");
  this->declare_parameter<std::vector<double>>("kitchen_transport_joints",std::vector<double>{});
  this->declare_parameter<std::string>("kitchen_transport_planner","PTP");
  this->declare_parameter<bool>("kitchen_require_upright_payload",false);
  this->declare_parameter<std::vector<double>>("kitchen_release_seed",std::vector<double>{});
  this->declare_parameter<std::string>("kitchen_collision_parts_json","");
  this->declare_parameter<std::string>("kitchen_initial_detector","");
  this->declare_parameter<std::string>("kitchen_close_detector","");
  this->declare_parameter<double>("kitchen_closing_position",.0235);

  this->declare_parameter<std::string>("r3_goal_uuid", "");
  this->declare_parameter<int>("r3_bt_generation", 0);

  // Create action server
  using namespace std::placeholders;
  action_server_ = rclcpp_action::create_server<PickPlaceMission>(
    this,
    "pick_place_mission",
    std::bind(&OrchestratorNode::handle_goal, this, _1, _2),
    std::bind(&OrchestratorNode::handle_cancel, this, _1),
    std::bind(&OrchestratorNode::handle_accepted, this, _1)
  );
}

OrchestratorNode::~OrchestratorNode()
{
}

rclcpp_action::GoalResponse OrchestratorNode::handle_goal(
  const rclcpp_action::GoalUUID & uuid,
  std::shared_ptr<const PickPlaceMission::Goal> goal)
{
  (void)uuid;
  RCLCPP_INFO(this->get_logger(), "Received PickPlaceMission goal request");

  // T017: Validate pick_pose but allow empty place_pose
  if (goal->pick_pose.header.frame_id.empty()) {
    RCLCPP_ERROR(this->get_logger(), "Rejecting goal request: 'pick_pose' has empty frame_id");
    return rclcpp_action::GoalResponse::REJECT;
  }

  RCLCPP_INFO(this->get_logger(), "Accepting goal request. Pick frame: '%s', Place frame: '%s'",
    goal->pick_pose.header.frame_id.c_str(),
    goal->place_pose.header.frame_id.empty() ? "None (Pick-only mode)" :
      goal->place_pose.header.frame_id.c_str());

  return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
}

rclcpp_action::CancelResponse OrchestratorNode::handle_cancel(
  const std::shared_ptr<GoalHandlePickPlace> goal_handle)
{
  (void)goal_handle;
  RCLCPP_INFO(this->get_logger(), "Received request to cancel active PickPlaceMission goal");
  return rclcpp_action::CancelResponse::ACCEPT;
}

void OrchestratorNode::handle_accepted(const std::shared_ptr<GoalHandlePickPlace> goal_handle)
{
  // Spawn background thread to execute the mission asynchronously so ROS executor is not blocked
  std::thread([this, goal_handle]() {
      this->execute(goal_handle);
  }).detach();
}

void OrchestratorNode::execute(const std::shared_ptr<GoalHandlePickPlace> goal_handle)
{
  std::lock_guard<std::mutex> lock(bt_mutex_);

  const auto uuid = rclcpp_action::to_string(goal_handle->get_goal_id());
  const auto generation = get_parameter("r3_bt_generation").as_int() + 1;
  set_parameters({rclcpp::Parameter("r3_goal_uuid", uuid),
      rclcpp::Parameter("r3_bt_generation", generation)});
  RCLCPP_INFO(this->get_logger(), "Executing PickPlaceMission generation %ld goal %s",
    generation, uuid.c_str());

  // Lazily construct bt_engine_ to safely pass shared_from_this()
  if (!bt_engine_) {
    bt_engine_ = std::make_unique<BehaviorTreeEngine>(shared_from_this());
  }

  // Get goal coordinates
  auto goal = goal_handle->get_goal();

  // Create feedback callback
  auto feedback_cb = [goal_handle](const std::string & phase, const std::string & step, int idx) {
      auto feedback = std::make_shared<PickPlaceMission::Feedback>();
      feedback->current_phase = phase;
      feedback->current_step = step;
      feedback->step_index = idx;
      goal_handle->publish_feedback(feedback);
    };

  // Resolve parameter if not set
  std::string xml_path = bt_xml_path_;
  if(this->get_parameter("continuous_mode").as_bool())this->get_parameter("bt_xml_path",xml_path);
  if (xml_path.empty()) {
    // Attempt to read parameter again in case it was updated
    this->get_parameter("bt_xml_path", xml_path);
  }

  if (xml_path.empty()) {
    RCLCPP_ERROR(this->get_logger(), "bt_xml_path parameter is empty! Cannot run Behavior Tree.");
    auto result = std::make_shared<PickPlaceMission::Result>();
    result->success = false;
    result->failure_reason = "XML_PATH_EMPTY";
    result->failed_step_index = 0;
    goal_handle->abort(result);
    return;
  }

  // Start Behavior Tree execution
  if (!bt_engine_->run(xml_path, goal->pick_pose, goal->place_pose, feedback_cb)) {
    RCLCPP_ERROR(this->get_logger(), "Failed to run Behavior Tree.");
    auto result = std::make_shared<PickPlaceMission::Result>();
    result->success = false;
    result->failure_reason = bt_engine_->getFailureReason();
    result->failed_step_index = bt_engine_->getFailedStepIndex();
    goal_handle->abort(result);
    return;
  }

  // Polling loop
  rclcpp::Rate rate(10);
  while (rclcpp::ok() && bt_engine_->isRunning()) {
    if (goal_handle->is_canceling()) {
      RCLCPP_INFO(this->get_logger(), "Mission goal is canceling. Halting BT...");
      bt_engine_->halt();
      auto result = std::make_shared<PickPlaceMission::Result>();
      result->success = false;
      result->failure_reason = "CANCELED";
      result->failed_step_index = bt_engine_->getFailedStepIndex();
      goal_handle->canceled(result);
      return;
    }
    rate.sleep();
  }

  // Handle final execution status
  auto status = bt_engine_->getStatus();
  auto result = std::make_shared<PickPlaceMission::Result>();

  if (status == BT::NodeStatus::SUCCESS) {
    RCLCPP_INFO(this->get_logger(), "Behavior Tree completed successfully.");
    result->success = true;
    result->failure_reason = "";
    result->failed_step_index = -1;
    goal_handle->succeed(result);
  } else {
    RCLCPP_ERROR(this->get_logger(), "Behavior Tree execution failed.");
    result->success = false;
    result->failure_reason = bt_engine_->getFailureReason();
    result->failed_step_index = bt_engine_->getFailedStepIndex();
    goal_handle->abort(result);
  }
}

}  // namespace pick_place_orchestrator

// Register as a component
#include "rclcpp_components/register_node_macro.hpp"
RCLCPP_COMPONENTS_REGISTER_NODE(pick_place_orchestrator::OrchestratorNode)
