#pragma once

#include <atomic>
#include <functional>
#include <memory>
#include <mutex>
#include <shared_mutex>
#include <utility>

#include <behaviortree_cpp/blackboard.h>

namespace pick_place_orchestrator
{
// ROS can retain a subscription or ready callback after its owner's tree has
// finished. It keeps this independent gate alive, never the dead BT node.
class TreeCallbackLifetime
{
public:
  void retire()
  {
    retired_.store(true);
    std::unique_lock<std::shared_mutex> lock(mutex_);
  }

  template<class Callback, class Argument>
  void dispatch(const Callback & callback, Argument && argument) const
  {
    if (retired_.load()) return;
    std::shared_lock<std::shared_mutex> lock(mutex_);
    if (!retired_.load()) {
      callback(std::forward<Argument>(argument));
    }
  }

private:
  mutable std::shared_mutex mutex_;
  std::atomic_bool retired_{false};
};

template<class Argument, class Callback>
std::function<void(Argument)> treeCallback(const BT::Blackboard::Ptr & board, Callback callback)
{
  std::shared_ptr<TreeCallbackLifetime> lifetime;
  (void)board->get("callback_lifetime", lifetime);
  return [lifetime, callback = std::move(callback)](Argument value) {
    if (lifetime) {
      lifetime->dispatch(callback, std::forward<Argument>(value));
    } else {
      callback(std::forward<Argument>(value));
    }
  };
}
}
