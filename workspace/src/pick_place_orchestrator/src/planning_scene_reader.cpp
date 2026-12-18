#include "pick_place_orchestrator/planning_scene_reader.hpp"
#include "pick_place_orchestrator/kitchen_payload.hpp"
#include <algorithm>
#include <nlohmann/json.hpp>
#include <rclcpp/serialization.hpp>
#include <sstream>
#include <type_traits>

namespace pick_place_orchestrator
{
using Steady = std::chrono::steady_clock;

rclcpp::Context::SharedPtr PlanningSceneReader::createContext()
{
  auto context = std::make_shared<rclcpp::Context>();
  context->init(0, nullptr);
  return context;
}

rclcpp::ExecutorOptions PlanningSceneReader::options(const rclcpp::Context::SharedPtr & context)
{
  rclcpp::ExecutorOptions result;
  result.context = context;
  return result;
}

PlanningSceneReader::PlanningSceneReader(const rclcpp::Node::SharedPtr & node)
: context_(createContext()),
  rpc_node_(rclcpp::Node::make_shared(
    "continuous_scene_rpc", rclcpp::NodeOptions().context(context_))),
  client_(rpc_node_->create_client<GetPlanningScene>("/get_planning_scene")),
  apply_client_(rpc_node_->create_client<ApplyPlanningScene>("/apply_planning_scene")),
  validity_client_(rpc_node_->create_client<GetStateValidity>("/check_state_validity")),
  fk_client_(rpc_node_->create_client<GetPositionFK>("/compute_fk")),
  executor_(options(context_))
{
  executor_.add_node(rpc_node_);
  worker_ = std::thread([this, logger = node->get_logger()] {
    try {
      while (!stop_ && context_->is_valid()) {
        executor_.spin_once(std::chrono::milliseconds(100));
        ++executor_polls_;
      }
    } catch (const std::exception & error) {
      RCLCPP_ERROR(logger, "Scene response executor stopped: %s", error.what());
    }
  });
}

PlanningSceneReader::~PlanningSceneReader()
{
  stop_ = true;
  if (worker_.joinable()) {
    worker_.join();
  }
  executor_.remove_node(rpc_node_);
  if (context_->is_valid()) {
    context_->shutdown("Continuous scene RPC client closed");
  }
}

rclcpp::Client<GetPlanningScene>::SharedPtr PlanningSceneReader::client()
{
  std::lock_guard<std::mutex> lock(reader_mutex_);
  return client_;
}

void PlanningSceneReader::replaceTimedOutReader(
  const rclcpp::Client<GetPlanningScene>::SharedPtr & expired)
{
  std::lock_guard<std::mutex> lock(reader_mutex_);
  if (client_ == expired) {
    client_ = rpc_node_->create_client<GetPlanningScene>("/get_planning_scene");
  }
}

rclcpp::Client<GetStateValidity>::SharedPtr PlanningSceneReader::validityClient()
{
  std::lock_guard<std::mutex> lock(reader_mutex_);
  return validity_client_;
}

void PlanningSceneReader::replaceTimedOutValidityClient(
  const rclcpp::Client<GetStateValidity>::SharedPtr & expired)
{
  std::lock_guard<std::mutex> lock(reader_mutex_);
  if (validity_client_ == expired) {
    validity_client_ = rpc_node_->create_client<GetStateValidity>("/check_state_validity");
  }
}

rclcpp::Client<GetPositionFK>::SharedPtr PlanningSceneReader::fkClient()
{
  std::lock_guard<std::mutex> lock(reader_mutex_);
  return fk_client_;
}

void PlanningSceneReader::replaceTimedOutFkClient(
  const rclcpp::Client<GetPositionFK>::SharedPtr & expired)
{
  std::lock_guard<std::mutex> lock(reader_mutex_);
  if (fk_client_ == expired) {
    fk_client_ = rpc_node_->create_client<GetPositionFK>("/compute_fk");
  }
}

std::optional<moveit_msgs::msg::PlanningScene> readPlanningScene(
  const rclcpp::Node::SharedPtr & node, const std::shared_ptr<PlanningSceneReader> & reader,
  const char * operation, unsigned int components, int attempts,
  std::chrono::milliseconds max_wall)
{
  static std::atomic<uint64_t> next_id{0};
  const auto id = ++next_id;
  const auto start = Steady::now();
  const auto logger = node->get_logger();
  const auto operation_name = std::string(operation);
  const auto target = kitchenPayload(node).target_class;
  const auto action = node->get_parameter_or<std::string>("r3_goal_uuid", "");
  const auto generation = node->get_parameter_or<int>("r3_bt_generation", 0);
  auto trace = [node, logger, id, start, operation_name, components, target, action, generation,
                 reader = std::weak_ptr<PlanningSceneReader>(reader)](const char * outcome, int attempt,
    const moveit_msgs::msg::PlanningScene * snapshot = nullptr) {
      std::ostringstream id_text;
      id_text << std::this_thread::get_id();
      nlohmann::json row = {
        {"operation", operation_name}, {"service", "/get_planning_scene"},
        {"request_id", id}, {"attempt", attempt}, {"components", components},
        {"target", target}, {"action_uuid", action}, {"bt_generation", generation},
        {"outcome", outcome}, {"thread_id", id_text.str()},
        {"monotonic_s", std::chrono::duration<double>(Steady::now().time_since_epoch()).count()},
        {"elapsed_ms", std::chrono::duration<double, std::milli>(Steady::now() - start).count()},
        {"ros_s", node->now().seconds()},
        {"callback_group", reader.expired() ? "default" : "isolated_scene_rpc"},
      };
      if (auto owner = reader.lock()) {
        row["executor_polls"] = owner->executorPolls();
      }
      if (const auto * run = std::getenv("MIE1075_RUN_ID")) {
        row["run_id"] = run;
      }
      if (snapshot) {
        row["world_ids"] = nlohmann::json::array();
        row["attached_ids"] = nlohmann::json::array();
        for (const auto & object : snapshot->world.collision_objects) {
          row["world_ids"].push_back(object.id);
        }
        for (const auto & object : snapshot->robot_state.attached_collision_objects) {
          row["attached_ids"].push_back(object.object.id);
        }
        rclcpp::SerializedMessage bytes;
        rclcpp::Serialization<moveit_msgs::msg::PlanningScene> serializer;
        serializer.serialize_message(snapshot, &bytes);
        row["response_scene_bytes"] = bytes.size();
      }
      RCLCPP_INFO(logger, "MIE1075_R3_SCENE %s", row.dump().c_str());
    };

  auto request = std::make_shared<GetPlanningScene::Request>();
  request->components.components = components;
  const auto read_deadline = start + std::min(max_wall,
    std::chrono::milliseconds(1000 * (2 + 3 * attempts)));
  for (int trial = 1; trial <= attempts; ++trial) {
    const auto client = reader ? reader->client() : node->create_client<GetPlanningScene>(
      "/get_planning_scene");
    const auto observed = Steady::now();
    const auto discovery_budget = std::min(read_deadline - observed,
      std::chrono::duration_cast<Steady::duration>(std::chrono::seconds(2)));
    if (discovery_budget <= Steady::duration::zero()) {
      trace("read_budget_exhausted", trial);
      return std::nullopt;
    }
    if (!client->wait_for_service(discovery_budget)) {
      trace("service_unavailable", trial);
      return std::nullopt;
    }
    trace("send", trial);
    auto pending = client->async_send_request(request,
      [trace, trial](rclcpp::Client<GetPlanningScene>::SharedFuture) {
        trace("response_callback", trial);
      });
    const auto response_deadline = std::min(read_deadline, Steady::now() + std::chrono::seconds(3));
    if (pending.wait_until(response_deadline) == std::future_status::ready) {
      auto response = pending.get();
      trace("consumer_response", trial, &response->scene);
      return std::move(response->scene);
    }
    const bool retired = client->remove_pending_request(pending);
    trace(retired ? "response_timeout_retired" : "deadline_response_race", trial);
    if (reader && trial < attempts) {
      reader->replaceTimedOutReader(client);
      trace("read_client_replaced", trial);
    }
  }
  return std::nullopt;
}

template<class Service, class ClientFactory, class RetireClient>
static std::shared_ptr<typename Service::Response> readRobotStateService(
  const rclcpp::Node::SharedPtr & node, const std::shared_ptr<PlanningSceneReader> & reader,
  const typename Service::Request & input, const char * operation, const char * service,
  std::chrono::milliseconds budget, ClientFactory get_client, RetireClient retire_client)
{
  static std::atomic<uint64_t> next_id{0};
  const auto start = Steady::now();
  const auto deadline = start + budget;
  const nlohmann::json context = {
    {"operation", operation}, {"service", service},
    {"request_id", ++next_id}, {"callback_group", reader ? "isolated_scene_rpc" : "default"},
    {"action_uuid", node->get_parameter_or<std::string>("r3_goal_uuid", "")},
    {"bt_generation", node->get_parameter_or<int>("r3_bt_generation", 0)},
    {"target", kitchenPayload(node).target_class},
    {"run_id", std::getenv("MIE1075_RUN_ID") ? std::getenv("MIE1075_RUN_ID") : ""},
  };
  auto trace = [node, context, start, owner = std::weak_ptr<PlanningSceneReader>(reader)](
    const char * outcome, int attempt, const typename Service::Response * response = nullptr)
  {
    auto row = context;
    const auto now = Steady::now();
    std::ostringstream thread;
    thread << std::this_thread::get_id();
    row["attempt"] = attempt;
    row["outcome"] = outcome;
    row["thread_id"] = thread.str();
    row["monotonic_s"] = std::chrono::duration<double>(now.time_since_epoch()).count();
    row["elapsed_ms"] = std::chrono::duration<double, std::milli>(now - start).count();
    row["ros_s"] = node->now().seconds();
    if (auto channel = owner.lock()) {
      row["executor_polls"] = channel->executorPolls();
    }
    if (response) {
      if constexpr (std::is_same_v<Service, GetStateValidity>) {
        row["state_valid"] = response->valid;
        row["contact_count"] = response->contacts.size();
      } else {
        row["moveit_error"] = response->error_code.val;
        row["pose_count"] = response->pose_stamped.size();
      }
    }
    RCLCPP_INFO(node->get_logger(), "MIE1075_R3_SCENE %s", row.dump().c_str());
  };
  auto request = std::make_shared<typename Service::Request>(input);
  for (int attempt = 1; attempt <= 2; ++attempt) {
    const auto client = get_client();
    const auto discovery = std::min(deadline - Steady::now(),
      std::chrono::duration_cast<Steady::duration>(std::chrono::seconds(2)));
    if (discovery <= Steady::duration::zero() || !client->wait_for_service(discovery)) {
      trace("service_unavailable", attempt);
      return nullptr;
    }
    trace("send", attempt);
    auto pending = client->async_send_request(request,
      [trace, attempt](typename rclcpp::Client<Service>::SharedFuture) {
        trace("response_callback", attempt);
      });
    const auto response_deadline = std::min(deadline, Steady::now() + std::chrono::seconds(2));
    if (pending.wait_until(response_deadline) == std::future_status::ready) {
      auto response = pending.get();
      trace("consumer_response", attempt, response.get());
      return response;
    }
    const bool retired = client->remove_pending_request(pending);
    trace(retired ? "response_timeout_retired" : "deadline_response_race", attempt);
    if (reader && attempt == 1) {
      retire_client(client);
    }
  }
  return nullptr;
}

std::shared_ptr<GetStateValidity::Response> checkSceneStateValidity(
  const rclcpp::Node::SharedPtr & node, const std::shared_ptr<PlanningSceneReader> & reader,
  const GetStateValidity::Request & request, const char * operation, std::chrono::milliseconds budget)
{
  return readRobotStateService<GetStateValidity>(node, reader, request, operation,
    "/check_state_validity", budget,
    [&] {return reader ? reader->validityClient() :
      node->create_client<GetStateValidity>("/check_state_validity");},
    [&](const auto & client) {reader->replaceTimedOutValidityClient(client);});
}

std::shared_ptr<GetPositionFK::Response> readMeasuredForwardKinematics(
  const rclcpp::Node::SharedPtr & node, const std::shared_ptr<PlanningSceneReader> & reader,
  const GetPositionFK::Request & request, const char * operation)
{
  return readRobotStateService<GetPositionFK>(node, reader, request, operation,
    "/compute_fk", std::chrono::seconds(5),
    [&] {return reader ? reader->fkClient() : node->create_client<GetPositionFK>("/compute_fk");},
    [&](const auto & client) {reader->replaceTimedOutFkClient(client);});
}

bool applyPlanningSceneOnce(
  const rclcpp::Node::SharedPtr & node, const std::shared_ptr<PlanningSceneReader> & reader,
  const moveit_msgs::msg::PlanningScene & diff, const char * operation)
{
  static std::atomic<uint64_t> next_id{0};
  const auto id = ++next_id;
  const auto start = Steady::now();
  nlohmann::json context = {
    {"operation", operation}, {"service", "/apply_planning_scene"}, {"request_id", id},
    {"callback_group", reader ? "isolated_scene_rpc" : "default"},
    {"action_uuid", node->get_parameter_or<std::string>("r3_goal_uuid", "")},
    {"bt_generation", node->get_parameter_or<int>("r3_bt_generation", 0)},
    {"target", kitchenPayload(node).target_class},
    {"changes_world", nlohmann::json::array()}, {"changes_attached", nlohmann::json::array()}
  };
  for (const auto & object : diff.world.collision_objects) {
    context["changes_world"].push_back({object.id, object.operation});
  }
  for (const auto & body : diff.robot_state.attached_collision_objects) {
    context["changes_attached"].push_back({body.object.id, body.object.operation});
  }
  auto trace = [context, start, node](const char * outcome) {
    auto row = context;
    std::ostringstream thread;
    thread << std::this_thread::get_id();
    const auto now = Steady::now();
    row["outcome"] = outcome;
    row["thread_id"] = thread.str();
    row["monotonic_s"] = std::chrono::duration<double>(now.time_since_epoch()).count();
    row["elapsed_ms"] = std::chrono::duration<double, std::milli>(now - start).count();
    row["ros_s"] = node->now().seconds();
    RCLCPP_INFO(node->get_logger(), "MIE1075_R3_SCENE %s", row.dump().c_str());
  };
  const auto client = reader ? reader->applyClient() :
    node->create_client<ApplyPlanningScene>("/apply_planning_scene");
  if (!client->wait_for_service(std::chrono::seconds(2))) {
    trace("service_unavailable");
    return false;
  }
  auto request = std::make_shared<ApplyPlanningScene::Request>();
  request->scene = diff;
  request->scene.is_diff = true;
  request->scene.robot_state.is_diff = true;
  trace("send");
  auto pending = client->async_send_request(request,
    [trace](rclcpp::Client<ApplyPlanningScene>::SharedFuture) {trace("response_callback");});
  if (pending.wait_for(std::chrono::seconds(5)) != std::future_status::ready) {
    const bool retired = client->remove_pending_request(pending);
    // A missing acknowledgement leaves server-side state unknown. A read or
    // terminal failure can follow. Never resend the scene write here.
    trace(retired ? "response_timeout_write_state_unknown" : "deadline_response_race");
    return false;
  }
  const bool accepted = pending.get()->success;
  trace(accepted ? "consumer_accepted" : "consumer_rejected");
  return accepted;
}
}
