#include "pick_place_orchestrator/back_up_loaded.hpp"
#include "pick_place_orchestrator/arm_execution_channel.hpp"
#include <cstdlib>
#include <string_view>
#include "pick_place_orchestrator/behavior_tree_engine.hpp"
#include "pick_place_orchestrator/behavior_tree_nodes.hpp"

#include <chrono>
#include <map>
#include <vector>
#include "pick_place_orchestrator/perception_acquire.hpp"
#include "pick_place_orchestrator/planning_scene_reader.hpp"

namespace pick_place_orchestrator
{

BehaviorTreeEngine::BehaviorTreeEngine(rclcpp::Node::SharedPtr node)
: node_(node)
{
  registerNodes();
}

BehaviorTreeEngine::~BehaviorTreeEngine()
{
  halt();
}

void BehaviorTreeEngine::registerNodes()
{
  // Note: Since BT_REGISTER_NODES macro registers them when plugins are loaded,
  // we can also register them programmatically here to ensure they are available
  // when compiled directly into the binary without dynamic library loading issues.
  factory_.registerNodeType<PerceptionAcquire>("PerceptionAcquire");
  factory_.registerNodeType<SupportContact>("SupportContact");
  factory_.registerNodeType<RequireFingerContacts>("RequireFingerContacts");
  factory_.registerNodeType<PlanGrasp>("PlanGrasp");
  factory_.registerNodeType<PlanKitchenGrasp>("PlanKitchenGrasp");
  factory_.registerNodeType<PlanPlace>("PlanPlace");
  factory_.registerNodeType<BackUpLoaded>("BackUpLoaded");
  factory_.registerNodeType<ToolOffset>("ToolOffset");
  factory_.registerNodeType<GripAlignment>("GripAlignment");
  factory_.registerNodeType<HoldMeasuredArm>("HoldMeasuredArm");
  factory_.registerNodeType<RelocalizeDock>("RelocalizeDock");
  factory_.registerNodeType<TargetAcquisition>("TargetAcquisition");
  factory_.registerNodeType<OptimizePoseAction>("OptimizePose");
  factory_.registerNodeType<NavigateToPoseAction>("NavigateToPose");
  factory_.registerNodeType<MoveArmAction>("MoveArm");
  factory_.registerNodeType<AttachPayloadAction>("AttachPayload");
  factory_.registerNodeType<DetachPayloadAction>("DetachPayload");
  factory_.registerNodeType<GripperControlAction>("GripperControl");
  factory_.registerNodeType<CheckPoseCondition>("CheckPoseCondition");
  factory_.registerNodeType<VisualServoAction>("VisualServo");
}

bool BehaviorTreeEngine::run(
  const std::string & xml_path,
  const geometry_msgs::msg::PoseStamped & pick_pose,
  const geometry_msgs::msg::PoseStamped & place_pose,
  FeedbackCallback feedback_cb)
{
  std::lock_guard<std::mutex> lock(mutex_);

  if (is_running_) {
    RCLCPP_ERROR(node_->get_logger(), "BehaviorTreeEngine: Already running a tree!");
    return false;
  }

  // Join a completed previous tree before reusing the persistent executor.
  if(thread_.joinable())thread_.join();

  bool continuous=false;
  node_->get_parameter_or("continuous_mode",continuous,false);
  // One orchestrator engine exists per server. Retain at most two completed
  // trees until process teardown, including their subscription callback owners.
  static std::mutex owners_mutex;
  static std::map<BehaviorTreeEngine*, std::vector<BT::Tree>> owners;
  const char * reclaim_option = std::getenv("MIE1075_R6_RECLAIM_BT");
  const bool reclaim = continuous && reclaim_option && std::string_view(reclaim_option) == "1";
  if (reclaim && continuous_subtasks_>=3) {
    failure_reason_="CONTINUOUS_SUBTASK_LIMIT";
    failed_step_index_=0;
    return false;
  }
  if (reclaim && tree_.rootNode()!=nullptr && status_==BT::NodeStatus::SUCCESS &&
      callback_lifetime_) {
    callback_lifetime_->retire();
    tree_ = BT::Tree{};
    callback_lifetime_.reset();
    RCLCPP_INFO(node_->get_logger(), "R6 destroyed settled previous tree and retired callback gate");
  }
  if (continuous && tree_.rootNode()!=nullptr) {
    std::lock_guard<std::mutex> owner_lock(owners_mutex);
    auto & retired_trees_=owners[this];
    if (retired_trees_.size()>=2) {
      failure_reason_="CONTINUOUS_SUBTASK_LIMIT";
      failed_step_index_=0;
      return false;
    }
    // Subscription callbacks capture BT node owners. A completed tree is not
    // ticked again, but its owners must survive queued executor callbacks.
    retired_trees_.push_back(std::move(tree_));
    RCLCPP_INFO(node_->get_logger(), "Continuous BT lifetime retained: %zu completed trees", retired_trees_.size());
  }

  // Clear previous results
  failure_reason_ = "";
  failed_step_index_ = -1;
  status_ = BT::NodeStatus::IDLE;
  should_halt_ = false;

  // Create blackboard
  blackboard_ = BT::Blackboard::create();
  blackboard_->set("node", node_);
  if (reclaim) {
    callback_lifetime_ = std::make_shared<TreeCallbackLifetime>();
    blackboard_->set("callback_lifetime", callback_lifetime_);
  }
  if (continuous && !mission_transforms_) {
    mission_transforms_ = std::make_shared<MissionTransforms>(node_->get_clock());
  }
  if (mission_transforms_) {
    blackboard_->set("mission_transforms", mission_transforms_);
  }
  if (continuous && !scene_reader_) {
    scene_reader_ = std::make_shared<PlanningSceneReader>(node_);
  }
  blackboard_->set("scene_reader", scene_reader_);
  const char * arm_option = std::getenv("MIE1075_R5_BOUNDED_ARM");
  const char * base_option = std::getenv("MIE1075_R5_ISOLATED_OPTIMIZER");
  const bool use_arm = continuous && arm_option && std::string_view(arm_option) == "1";
  const bool use_base = continuous && base_option && std::string_view(base_option) == "1";
  const char * gripper_option=std::getenv("MIE1075_R5_ISOLATED_GRIPPER");
  const bool use_gripper=continuous && gripper_option && std::string_view(gripper_option)=="1";
  const char * plan_option=std::getenv("MIE1075_R5_ISOLATED_PICKUP_PLAN");
  const bool use_plan=continuous && plan_option && std::string_view(plan_option)=="1";
  if ((use_arm || use_base || use_gripper || use_plan) && !arm_execution_) {
    arm_execution_ = std::make_shared<ArmExecutionChannel>(node_,use_base,use_gripper,use_plan);
  }
  blackboard_->set("pickup_plan_channel",use_plan ? arm_execution_ : nullptr);
  blackboard_->set("gripper_callback_client",use_gripper ? arm_execution_->gripper() : nullptr);
  blackboard_->set("arm_execution", use_arm ? arm_execution_ : nullptr);
  blackboard_->set("optimizer_callback_client", use_base ? arm_execution_->optimizer() : nullptr);
  blackboard_->set("optimizer_receipt_client", use_base ? arm_execution_->receipt() : nullptr);
  blackboard_->set("pick_pose", pick_pose);
  blackboard_->set("place_pose", place_pose);
  bool kitchen=false;node_->get_parameter_or("kitchen_objects_enabled",kitchen,false);
  if(kitchen){blackboard_->set("kitchen_initial_detector",node_->get_parameter("kitchen_initial_detector").as_string());blackboard_->set("kitchen_close_detector",node_->get_parameter("kitchen_close_detector").as_string());blackboard_->set("kitchen_target_class",node_->get_parameter("kitchen_target_class").as_string());blackboard_->set("kitchen_grasp_height",node_->get_parameter("kitchen_grasp_height").as_double());blackboard_->set("kitchen_closing_position",node_->get_parameter("kitchen_closing_position").as_double());}


  blackboard_->set("continuous_place_planner",node_->get_parameter_or<std::string>("continuous_place_planner","PTP"));
  blackboard_->set("current_phase", std::string("IDLE"));
  blackboard_->set("current_step", std::string("IDLE"));
  blackboard_->set("step_index", 0);
  blackboard_->set("failure_reason", std::string(""));
  blackboard_->set("failed_step_index", -1);

  // Load tree
  try {
    tree_ = factory_.createTreeFromFile(xml_path, blackboard_);
  } catch (const std::exception & e) {
    RCLCPP_ERROR(node_->get_logger(), "BehaviorTreeEngine: Failed to load BT XML: %s", e.what());
    failure_reason_ = std::string("XML_LOAD_FAILED: ") + e.what();
    failed_step_index_ = 0;
    return false;
  }

  if (reclaim) ++continuous_subtasks_;
  is_running_ = true;
  thread_ = std::thread(&BehaviorTreeEngine::executeLoop, this, xml_path, feedback_cb);
  return true;
}

void BehaviorTreeEngine::halt()
{
  should_halt_ = true;
  if (thread_.joinable()) {
    thread_.join();
  }
  is_running_ = false;
}

bool BehaviorTreeEngine::isRunning() const
{
  return is_running_;
}

BT::NodeStatus BehaviorTreeEngine::getStatus() const
{
  return status_;
}

std::string BehaviorTreeEngine::getFailureReason() const
{
  std::lock_guard<std::mutex> lock(mutex_);
  return failure_reason_;
}

int BehaviorTreeEngine::getFailedStepIndex() const
{
  std::lock_guard<std::mutex> lock(mutex_);
  return failed_step_index_;
}

void BehaviorTreeEngine::executeLoop(const std::string & xml_path, FeedbackCallback feedback_cb)
{
  RCLCPP_INFO(node_->get_logger(), "BehaviorTreeEngine: Starting execution loop for tree: %s",
      xml_path.c_str());

  BT::NodeStatus status = BT::NodeStatus::RUNNING;
  auto rate = std::chrono::milliseconds(100);

  while (rclcpp::ok() && !should_halt_ && status == BT::NodeStatus::RUNNING) {
    try {
      status = tree_.tickExactlyOnce();
    } catch (const std::exception & e) {
      RCLCPP_ERROR(node_->get_logger(), "BehaviorTreeEngine: Exception during BT tick: %s",
          e.what());
      status = BT::NodeStatus::FAILURE;

      std::lock_guard<std::mutex> lock(mutex_);
      failure_reason_ = std::string("EXCEPTION_DURING_TICK: ") + e.what();
      failed_step_index_ = blackboard_->get<int>("step_index");
    }

    status_ = status;

    // Propagate blackboard values to action feedback
    std::string phase = blackboard_->get<std::string>("current_phase");
    std::string step = blackboard_->get<std::string>("current_step");
    int idx = blackboard_->get<int>("step_index");
    if (feedback_cb) {
      feedback_cb(phase, step, idx);
    }

    std::this_thread::sleep_for(rate);
  }

  if (should_halt_) {
    RCLCPP_INFO(node_->get_logger(), "BehaviorTreeEngine: Halting active BT.");
    tree_.haltTree();
    status_ = BT::NodeStatus::FAILURE;

    std::lock_guard<std::mutex> lock(mutex_);
    failure_reason_ = "PREEMPTED";
    failed_step_index_ = blackboard_->get<int>("step_index");
  }

  if (status_ == BT::NodeStatus::FAILURE) {
    std::lock_guard<std::mutex> lock(mutex_);
    std::string reason = blackboard_->get<std::string>("failure_reason");
    if (!reason.empty()) {
      failure_reason_ = reason;
    } else if (failure_reason_.empty()) {
      failure_reason_ = "BT_EXECUTION_FAILURE";
    }
    failed_step_index_ = blackboard_->get<int>("failed_step_index");
    if (failed_step_index_ == -1) {
      failed_step_index_ = blackboard_->get<int>("step_index");
    }
  }

  RCLCPP_INFO(node_->get_logger(), "BehaviorTreeEngine: Execution loop finished with status: %s",
    BT::toStr(status_.load()).c_str());

  is_running_ = false;
}

}  // namespace pick_place_orchestrator
