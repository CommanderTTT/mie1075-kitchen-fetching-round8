#pragma once

#include <algorithm>
#include <cstdint>
#include <iomanip>
#include <sstream>
#include <string>
#include <vector>

#include <moveit_msgs/msg/planning_scene.hpp>

namespace pick_place_orchestrator
{
// Version the geometry used for an unexecuted grasp. Joint feedback and
// message stamps change independently of collision geometry.
inline std::string graspSceneRevision(const moveit_msgs::msg::PlanningScene & scene)
{
  std::vector<std::string> geometry;
  for (auto shape : scene.world.collision_objects) {
    shape.header.stamp = {};
    geometry.push_back(rosidl_generator_traits::to_yaml(shape));
  }
  for (auto attachment : scene.robot_state.attached_collision_objects) {
    attachment.object.header.stamp = {};
    std::sort(attachment.touch_links.begin(), attachment.touch_links.end());
    geometry.push_back(rosidl_generator_traits::to_yaml(attachment));
  }
  std::sort(geometry.begin(), geometry.end());
  geometry.push_back(rosidl_generator_traits::to_yaml(scene.allowed_collision_matrix));
  auto octomap = scene.world.octomap;
  octomap.header.stamp = {};
  octomap.octomap.header.stamp = {};
  geometry.push_back(rosidl_generator_traits::to_yaml(octomap));

  uint64_t digest = 14695981039346656037ULL;
  for (const auto & item : geometry) {
    for (unsigned char byte : item) {
      digest = (digest ^ byte) * 1099511628211ULL;
    }
    digest = (digest ^ 0xff) * 1099511628211ULL;
  }
  std::ostringstream revision;
  revision << std::hex << std::setw(16) << std::setfill('0') << digest;
  return revision.str();
}
}
