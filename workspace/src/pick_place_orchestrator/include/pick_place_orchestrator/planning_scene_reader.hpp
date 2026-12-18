#pragma once

#include <moveit_msgs/srv/get_planning_scene.hpp>
#include <moveit_msgs/srv/apply_planning_scene.hpp>
#include <moveit_msgs/srv/get_state_validity.hpp>
#include <moveit_msgs/srv/get_position_fk.hpp>
#include <rclcpp/executors/single_threaded_executor.hpp>
#include <rclcpp/rclcpp.hpp>
#include <atomic>
#include <chrono>
#include <mutex>
#include <optional>
#include <thread>

namespace pick_place_orchestrator
{
using GetPlanningScene = moveit_msgs::srv::GetPlanningScene;
using ApplyPlanningScene = moveit_msgs::srv::ApplyPlanningScene;
using GetStateValidity = moveit_msgs::srv::GetStateValidity;
using GetPositionFK = moveit_msgs::srv::GetPositionFK;

class PlanningSceneReader
{
public:
  explicit PlanningSceneReader(const rclcpp::Node::SharedPtr & node);
  ~PlanningSceneReader();

  rclcpp::Client<GetPlanningScene>::SharedPtr client();
  void replaceTimedOutReader(const rclcpp::Client<GetPlanningScene>::SharedPtr & expired);
  rclcpp::Client<ApplyPlanningScene>::SharedPtr applyClient() const {return apply_client_;}
  rclcpp::Client<GetStateValidity>::SharedPtr validityClient();
  void replaceTimedOutValidityClient(const rclcpp::Client<GetStateValidity>::SharedPtr & expired);
  rclcpp::Client<GetPositionFK>::SharedPtr fkClient();
  void replaceTimedOutFkClient(const rclcpp::Client<GetPositionFK>::SharedPtr & expired);
  uint64_t executorPolls() const {return executor_polls_.load();}

private:
  static rclcpp::Context::SharedPtr createContext();
  static rclcpp::ExecutorOptions options(const rclcpp::Context::SharedPtr & context);

  rclcpp::Context::SharedPtr context_;
  rclcpp::Node::SharedPtr rpc_node_;
  rclcpp::Client<GetPlanningScene>::SharedPtr client_;
  rclcpp::Client<ApplyPlanningScene>::SharedPtr apply_client_;
  rclcpp::Client<GetStateValidity>::SharedPtr validity_client_;
  rclcpp::Client<GetPositionFK>::SharedPtr fk_client_;
  std::mutex reader_mutex_;
  rclcpp::executors::SingleThreadedExecutor executor_;
  std::atomic<bool> stop_{false};
  std::atomic<uint64_t> executor_polls_{0};
  std::thread worker_;
};

std::optional<moveit_msgs::msg::PlanningScene> readPlanningScene(
  const rclcpp::Node::SharedPtr & node, const std::shared_ptr<PlanningSceneReader> & reader,
  const char * operation, unsigned int components, int attempts,
  std::chrono::milliseconds max_wall = std::chrono::milliseconds::max());

std::shared_ptr<GetStateValidity::Response> checkSceneStateValidity(
  const rclcpp::Node::SharedPtr & node, const std::shared_ptr<PlanningSceneReader> & reader,
  const GetStateValidity::Request & request, const char * operation,
  std::chrono::milliseconds budget = std::chrono::seconds(5));

std::shared_ptr<GetPositionFK::Response> readMeasuredForwardKinematics(
  const rclcpp::Node::SharedPtr & node, const std::shared_ptr<PlanningSceneReader> & reader,
  const GetPositionFK::Request & request, const char * operation);

bool applyPlanningSceneOnce(
  const rclcpp::Node::SharedPtr & node, const std::shared_ptr<PlanningSceneReader> & reader,
  const moveit_msgs::msg::PlanningScene & diff, const char * operation);
}
