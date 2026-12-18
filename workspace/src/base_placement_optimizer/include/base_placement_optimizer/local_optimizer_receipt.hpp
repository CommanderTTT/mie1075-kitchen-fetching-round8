#pragma once

#include <chrono>
#include <cstdint>
#include <cstdlib>
#include <exception>
#include <memory>
#include <string>
#include <filesystem>
#include <fstream>
#include <string_view>

#include <rclcpp/serialization.hpp>
#include <rclcpp/serialized_message.hpp>
#include "base_placement_optimizer/action/optimize_placement.hpp"

namespace base_placement_optimizer::local_receipt
{
using Result=action::OptimizePlacement::Result;
using Path=std::filesystem::path;
using Clock=std::chrono::steady_clock;

inline uint64_t nanos(Clock::time_point time)
{
  return static_cast<uint64_t>(
    std::chrono::duration_cast<std::chrono::nanoseconds>(time.time_since_epoch()).count());
}

inline Path location(uint64_t request)
{
  const char *option=std::getenv("MIE1075_R5_OPTIMIZER_LOCAL_RECEIPT");
  const char *directory=std::getenv("GRASP_EVIDENCE");
  const char *allowed=std::getenv("MIE1075_EVIDENCE_ROOT");
  if (!request || !option || std::string_view(option)!="1" || !directory || !allowed ||
      !Path(directory).is_absolute() || !Path(allowed).is_absolute()) {
    return {};
  }
  std::error_code error;
  const auto root=std::filesystem::canonical(allowed,error);
  if (error) return {};
  const auto owned=std::filesystem::canonical(directory,error);
  if (error || !std::filesystem::is_directory(owned,error) || error) return {};
  const auto relative=owned.lexically_relative(root);
  if (relative.empty() || relative=="." || *relative.begin()=="..") return {};
  return owned/("r5_optimizer_result_"+std::to_string(request)+".cdr");
}

struct Header
{
  uint64_t magic;
  uint64_t request;
  uint64_t completion_ns;
  uint64_t bytes;
};

constexpr uint64_t magic_tag=0x4d49453130373501ULL;
constexpr uint64_t max_payload=32768;

inline bool write(const Path &path,uint64_t request,const Result &result)
{
  if (path.empty()) return false;
  rclcpp::SerializedMessage serialized;
  rclcpp::Serialization<Result> serializer;
  serializer.serialize_message(&result,&serialized);
  const auto &buffer=serialized.get_rcl_serialized_message();
  if (!buffer.buffer_length || buffer.buffer_length>max_payload) return false;
  const Header header{magic_tag,request,nanos(Clock::now()),buffer.buffer_length};
  Path temporary=path;
  temporary += ".pending";
  std::error_code error;
  if (std::filesystem::exists(path,error) || error) return false;
  std::ofstream file(temporary,std::ios::binary|std::ios::trunc);
  file.write(reinterpret_cast<const char *>(&header),sizeof(header));
  file.write(reinterpret_cast<const char *>(buffer.buffer),buffer.buffer_length);
  file.close();
  if (file) {
    std::filesystem::rename(temporary,path,error);
    if (!error) return true;
  }
  std::filesystem::remove(temporary,error);
  return false;
}

inline Result::SharedPtr read(const Path &path,uint64_t request,Clock::time_point now)
{
  if (path.empty()) return {};
  std::ifstream file(path,std::ios::binary);
  Header header{};
  if (!file.read(reinterpret_cast<char *>(&header),sizeof(header)) ||
      header.magic!=magic_tag || header.request!=request || header.completion_ns<request ||
      header.completion_ns>nanos(now) || nanos(now)-request>=8000000000ULL ||
      !header.bytes || header.bytes>max_payload) {
    return {};
  }
  rclcpp::SerializedMessage message(header.bytes);
  auto &buffer=message.get_rcl_serialized_message();
  if (!file.read(reinterpret_cast<char *>(buffer.buffer),header.bytes) ||
      file.peek()!=std::char_traits<char>::eof()) {
    return {};
  }
  buffer.buffer_length=header.bytes;
  try {
    auto result=std::make_shared<Result>();
    rclcpp::Serialization<Result> deserializer;
    deserializer.deserialize_message(&message,result.get());
    return result;
  } catch (const std::exception &) {
    return {};
  }
}
}  // namespace base_placement_optimizer::local_receipt
