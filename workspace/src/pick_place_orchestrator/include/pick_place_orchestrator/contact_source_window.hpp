#pragma once

#include <cstdint>
#include <deque>
#include <optional>

namespace pick_place_orchestrator
{
// Navigation can consume the newest already-received bilateral sample within
// its existing clock window. A newer future packet cannot hide that sample.
class ContactSourceWindow
{
public:
  void update(std::int64_t source_ns)
  {
    stamps_.push_back(source_ns);
    if (stamps_.size() > 64) {
      stamps_.pop_front();
    }
  }

  std::optional<std::int64_t> newestFresh(std::int64_t now_ns) const
  {
    std::optional<std::int64_t> newest;
    for (const auto stamp : stamps_) {
      const auto age = now_ns - stamp;
      if (-20000000 <= age && age <= 500000000 && (!newest || stamp > *newest)) {
        newest = stamp;
      }
    }
    return newest;
  }

private:
  std::deque<std::int64_t> stamps_;
};
}  // namespace pick_place_orchestrator
