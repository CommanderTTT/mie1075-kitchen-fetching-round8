#pragma once

#include <memory>
#include <behaviortree_cpp/blackboard.h>
#include <rclcpp/clock.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

namespace pick_place_orchestrator
{
// One listener per mission engine, with the same ROS clock and TF subscriptions.
// Node-specific observation request state is deliberately kept outside this cache.
struct MissionTransforms
{
  explicit MissionTransforms(const rclcpp::Clock::SharedPtr & clock)
  : buffer(clock), listener(buffer) {}

  tf2_ros::Buffer buffer;
  tf2_ros::TransformListener listener;
};

inline std::shared_ptr<MissionTransforms> missionTransforms(
    const BT::Blackboard::Ptr & board, const rclcpp::Clock::SharedPtr & clock)
{
  std::shared_ptr<MissionTransforms> shared;
  if (board->get("mission_transforms", shared) && shared) {
    return shared;
  }
  return std::make_shared<MissionTransforms>(clock);
}
}
