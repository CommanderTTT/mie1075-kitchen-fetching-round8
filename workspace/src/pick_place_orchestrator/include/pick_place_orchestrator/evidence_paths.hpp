#pragma once

#include <cstdlib>
#include <filesystem>

namespace pick_place_orchestrator
{
inline bool isWorkspaceEvidencePath(const std::filesystem::path & path)
{
  const char * configured = std::getenv("MIE1075_EVIDENCE_ROOT");
  if (!configured || !path.is_absolute()) {
    return false;
  }
  const auto root = std::filesystem::weakly_canonical(configured);
  const auto resolved = std::filesystem::weakly_canonical(path);
  const auto relative = resolved.lexically_relative(root);
  return !relative.empty() && *relative.begin() != "..";
}
}  // namespace pick_place_orchestrator
