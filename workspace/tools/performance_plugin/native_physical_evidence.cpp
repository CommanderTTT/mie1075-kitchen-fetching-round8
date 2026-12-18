#include <gz/msgs/contacts.pb.h>
#include <gz/plugin/Register.hh>
#include <gz/sim/EntityComponentManager.hh>
#include <gz/sim/System.hh>
#include <gz/sim/Util.hh>
#include <gz/sim/components/Collision.hh>
#include <gz/sim/components/ContactSensor.hh>
#include <gz/sim/components/ContactSensorData.hh>
#include <gz/sim/components/Joint.hh>
#include <gz/sim/components/JointPosition.hh>
#include <gz/sim/components/Name.hh>
#include <gz/sim/components/ParentEntity.hh>

#include <google/protobuf/util/json_util.h>
#include <rclcpp/rclcpp.hpp>
#include <ros_gz_bridge/convert/ros_gz_interfaces.hpp>
#include <nlohmann/json.hpp>

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <stdexcept>
#include <memory>
#include <string>
#include <utility>
#include <vector>

namespace mie1075
{
namespace
{
using gz::sim::Entity;
namespace component = gz::sim::components;
using Json = nlohmann::json;
using ContactPair = std::pair<std::string, std::string>;

constexpr std::array<const char *, 3> payload_names{"salt_jar", "mustard_bottle", "tea_box"};

struct PayloadSensor
{
  std::vector<Entity> collisions;
  std::vector<ContactPair> recorded_pairs;
  int64_t last_record_ns = -50000000;
  int64_t last_send_ns = -20000000;
  rclcpp::Publisher<ros_gz_interfaces::msg::Contacts>::SharedPtr publisher;
};

struct AuditSensor
{
  Entity collision;
  std::string topic;
  std::vector<ContactPair> last_pairs;
  int64_t last_publish_ns = -50000000;
};

constexpr int64_t contact_period_ns = 50000000;
constexpr int64_t joint_period_ns = 100000000;
constexpr char left_finger[] = "finger_left_joint";
constexpr char right_finger[] = "finger_right_joint";
constexpr std::array<const char *, 6> arm_names{
  "ur5e_shoulder_pan_joint", "ur5e_shoulder_lift_joint", "ur5e_elbow_joint",
  "ur5e_wrist_1_joint", "ur5e_wrist_2_joint", "ur5e_wrist_3_joint"};

double monotonicSeconds()
{
  return std::chrono::duration<double>(
    std::chrono::steady_clock::now().time_since_epoch()).count();
}
}  // namespace

class NativePhysicalEvidence :
  public gz::sim::System, public gz::sim::ISystemConfigure, public gz::sim::ISystemPostUpdate
{
public:
  void Configure(
    const Entity &, const std::shared_ptr<const sdf::Element> & sdf,
    gz::sim::EntityComponentManager &, gz::sim::EventManager &) override
  {
    const char * evidence = std::getenv("GRASP_EVIDENCE");
    if (evidence == nullptr || !std::filesystem::path(evidence).is_absolute()) {
      throw std::runtime_error("Native physical evidence requires an absolute session path");
    }
    expected_sensors_ = sdf->Get<unsigned int>("expected_environment_sensor_count");
    output_.open(std::filesystem::path(evidence) / "native_physical_evidence.jsonl");
    if (!output_) {
      throw std::runtime_error("Could not open native_physical_evidence.jsonl");
    }
    output_.exceptions(std::ios::badbit | std::ios::failbit);
    payload_native_ = sdf->Get<bool>("native_payload_contact", false).first;
    if (payload_native_) {
      contact_context_ = std::make_shared<rclcpp::Context>();
      contact_context_->init(0, nullptr);
      rclcpp::NodeOptions options;
      options.context(contact_context_);
      options.enable_rosout(false);
      options.start_parameter_services(false);
      options.start_parameter_event_publisher(false);
      contact_node_ = std::make_shared<rclcpp::Node>("r8_native_payload_contact", options);
      for (size_t index = 0; index < payload_names.size(); ++index) {
        payloads_[index].publisher =
          contact_node_->create_publisher<ros_gz_interfaces::msg::Contacts>(
          std::string("/continuous/contacts/") + payload_names[index], rclcpp::QoS(10));
      }
    }
  }

  void PostUpdate(
    const gz::sim::UpdateInfo & info,
    const gz::sim::EntityComponentManager & entities) override
  {
    if (info.paused || info.dt <= std::chrono::steady_clock::duration::zero()) {
      return;
    }
    const int64_t sim_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(
      info.simTime).count();
    if (sensors_.size() != expected_sensors_ && sim_ns >= next_discovery_ns_) {
      discoverSensors(entities);
      next_discovery_ns_ = sim_ns + 1000000000;
    }
    if ((std::find(fingers_.begin(), fingers_.end(), gz::sim::kNullEntity) != fingers_.end() ||
      std::find(arm_.begin(), arm_.end(), gz::sim::kNullEntity) != arm_.end()) &&
      sim_ns >= next_joint_discovery_ns_)
    {
      discoverJoints(entities);
      next_joint_discovery_ns_ = sim_ns + 1000000000;
    }
    bool wrote = false;
    const double wall = monotonicSeconds();
    for (auto & sensor : sensors_) {
      wrote = logContact(entities, sensor, sim_ns, wall) || wrote;
    }
    if (payload_native_) {
      if (sim_ns >= next_payload_discovery_ns_) {
        discoverPayloadCollisions(entities);
        next_payload_discovery_ns_ = sim_ns + 1000000000;
      }
      for (size_t index = 0; index < payloads_.size(); ++index) {
        wrote = relayPayload(entities, index, sim_ns, wall) || wrote;
      }
    }
    if (sim_ns >= next_joint_sample_ns_) {
      // The strict initial-state check chooses one nearest row for the arm
      // and fingers together. Emit a coherent full row before the legacy
      // finger-only row at the identical source timestamp.
      const std::array<Entity, 8> full_ids{arm_[0], arm_[1], arm_[2], arm_[3],
        arm_[4], arm_[5], fingers_[0], fingers_[1]};
      const std::array<const char *, 8> full_names{arm_names[0], arm_names[1],
        arm_names[2], arm_names[3], arm_names[4], arm_names[5], left_finger, right_finger};
      wrote = logJoints(entities, full_ids, full_names, sim_ns, wall, "native_arm_joint_position") || wrote;
      wrote = logJoints(entities, fingers_, finger_names_, sim_ns, wall, "native_finger_joint_position") || wrote;
      next_joint_sample_ns_ = sim_ns + joint_period_ns;
    }
    if (wrote) {
      output_.flush();
    }
  }

private:
  void discoverPayloadCollisions(const gz::sim::EntityComponentManager & entities)
  {
    for (auto & payload : payloads_) {
      payload.collisions.clear();
    }
    entities.Each<component::Collision, component::ContactSensorData, component::ParentEntity>(
      [this, &entities](const Entity & id, const component::Collision *,
        const component::ContactSensorData *, const component::ParentEntity * parent)
      {
        const auto * link_parent = entities.Component<component::ParentEntity>(parent->Data());
        const auto * model_name = link_parent == nullptr ? nullptr :
          entities.Component<component::Name>(link_parent->Data());
        const auto * link_name = entities.Component<component::Name>(parent->Data());
        if (model_name == nullptr || link_name == nullptr || link_name->Data() != "link") {
          return true;
        }
        for (size_t index = 0; index < payload_names.size(); ++index) {
          if (model_name->Data() == payload_names[index]) {
            payloads_[index].collisions.push_back(id);
          }
        }
        return true;
      });
  }

  bool relayPayload(
    const gz::sim::EntityComponentManager & entities, size_t index, int64_t sim_ns, double wall)
  {
    auto & payload = payloads_[index];
    std::vector<ContactPair> pairs;
    bool contains_robot = false;
    for (const auto & id : payload.collisions) {
      const auto * data = entities.Component<component::ContactSensorData>(id);
      if (data == nullptr) {
        continue;
      }
      for (const auto & contact : data->Data().contact()) {
        pairs.emplace_back(contact.collision1().name(), contact.collision2().name());
        contains_robot = contains_robot || pairs.back().first.rfind("mobile_manipulator::", 0) == 0 ||
          pairs.back().second.rfind("mobile_manipulator::", 0) == 0;
      }
    }
    std::sort(pairs.begin(), pairs.end());
    const bool changed = pairs != payload.recorded_pairs;
    // Retain the independent journal's 20 Hz plus each pair transition.
    const bool record = changed || sim_ns - payload.last_record_ns >= contact_period_ns;
    // 50 Hz source-time delivery plus every pair transition. Publish no
    // inferred contacts; an empty physics snapshot never proves a grasp.
    const bool publish = !pairs.empty() && (changed || sim_ns - payload.last_send_ns >= 20000000);
    if (!record && !publish) {
      return false;
    }
    gz::msgs::Contacts message;
    auto * source = message.mutable_header()->mutable_stamp();
    source->set_sec(sim_ns / 1000000000);
    source->set_nsec(sim_ns % 1000000000);
    for (const auto & id : payload.collisions) {
      const auto * data = entities.Component<component::ContactSensorData>(id);
      if (data == nullptr) {
        continue;
      }
      for (const auto & source_contact : data->Data().contact()) {
        auto * contact = message.add_contact();
        contact->CopyFrom(source_contact);
        contact->mutable_header()->mutable_stamp()->CopyFrom(*source);
      }
    }
    if (publish) {
      ros_gz_interfaces::msg::Contacts stamped;
      ros_gz_bridge::convert_gz_to_ros(message, stamped);
      payload.publisher->publish(stamped);
      payload.last_send_ns = sim_ns;
    }
    if (record) {
      const Json envelope = {{"kind", "contacts"}, {"wall", wall},
        {"sim", sim_ns * 1e-9}, {"class", payload_names[index]},
        {"contact_collision_count", payload.collisions.size()},
        {"contains_robot_contact", contains_robot}};
      writeContacts(envelope, message);
      payload.recorded_pairs = std::move(pairs);
      payload.last_record_ns = sim_ns;
    }
    return record;
  }

  void discoverSensors(const gz::sim::EntityComponentManager & entities)
  {
    sensors_.clear();
    entities.Each<component::ContactSensor, component::ParentEntity, component::Name>(
      [this, &entities](const Entity & sensor_entity, const component::ContactSensor * sensor,
        const component::ParentEntity * parent, const component::Name * name)
      {
        if (name->Data().rfind("continuous_audit_", 0) != 0) {
          return true;
        }
        auto contact = sensor->Data()->GetElement("contact");
        const auto collision_name = contact->Get<std::string>("collision");
        auto collisions = entities.ChildrenByComponents(
          parent->Data(), component::Collision(), component::Name(collision_name));
        if (collisions.size() == 1) {
          sensors_.push_back({collisions.front(),
            "/" + gz::sim::scopedName(sensor_entity, entities, "/") + "/contact", {}});
        }
        return true;
      });
  }

  void discoverJoints(const gz::sim::EntityComponentManager & entities)
  {
    entities.Each<component::Joint, component::ParentEntity, component::Name>(
      [this, &entities](const Entity & entity, const component::Joint *,
        const component::ParentEntity * parent, const component::Name * name)
      {
        const auto * model_name = entities.Component<component::Name>(parent->Data());
        if (model_name == nullptr || model_name->Data() != "mobile_manipulator") {
          return true;
        }
        if (name->Data() == left_finger) {
          fingers_[0] = entity;
        } else if (name->Data() == right_finger) {
          fingers_[1] = entity;
        }
        for (size_t i = 0; i < arm_names.size(); ++i) {
          if (name->Data() == arm_names[i]) {
            arm_[i] = entity;
          }
        }
        return true;
      });
  }

  bool logContact(
    const gz::sim::EntityComponentManager & entities, AuditSensor & sensor,
    int64_t sim_ns, double wall)
  {
    const auto * contact = entities.Component<component::ContactSensorData>(sensor.collision);
    if (contact == nullptr || contact->Data().contact_size() == 0) {
      sensor.last_pairs.clear();
      return false;
    }

    std::vector<ContactPair> pairs;
    for (const auto & item : contact->Data().contact()) {
      pairs.emplace_back(item.collision1().name(), item.collision2().name());
    }
    std::sort(pairs.begin(), pairs.end());
    if (pairs == sensor.last_pairs && sim_ns - sensor.last_publish_ns < contact_period_ns) {
      return false;
    }

    auto message = contact->Data();
    auto * source = message.mutable_header()->mutable_stamp();
    source->set_sec(sim_ns / 1000000000);
    source->set_nsec(sim_ns % 1000000000);
    for (auto & item : *message.mutable_contact()) {
      item.mutable_header()->mutable_stamp()->CopyFrom(*source);
    }
    const Json envelope = {{"kind", "environment_contacts"}, {"wall", wall},
      {"sim", sim_ns * 1e-9}, {"topic", sensor.topic}};
    writeContacts(envelope, message);
    sensor.last_pairs = std::move(pairs);
    sensor.last_publish_ns = sim_ns;
    return true;
  }

  template<size_t N>
  bool logJoints(
    const gz::sim::EntityComponentManager & entities, const std::array<Entity, N> & ids,
    const std::array<const char *, N> & names, int64_t sim_ns, double wall, const char * topic)
  {
    std::array<double, N> position;
    for (size_t i = 0; i < ids.size(); ++i) {
      if (ids[i] == gz::sim::kNullEntity) {
        return false;
      }
      const auto * joint = entities.Component<component::JointPosition>(ids[i]);
      if (joint == nullptr || joint->Data().size() != 1 || !std::isfinite(joint->Data().front())) {
        return false;
      }
      position[i] = joint->Data().front();
    }
    const Json msg = {{"header", {{"stamp", {{"sec", sim_ns / 1000000000},
        {"nanosec", sim_ns % 1000000000}}}}}, {"name", names},
      {"position", position}};
    const Json envelope = {{"kind", "joints"}, {"wall", wall}, {"sim", sim_ns * 1e-9},
      {"topic", topic}};
    writeRecord(envelope, msg.dump());
    return true;
  }

  void writeContacts(const Json & envelope, const gz::msgs::Contacts & message)
  {
    std::string encoded;
    google::protobuf::util::JsonPrintOptions options;
    options.preserve_proto_field_names = true;
    if (!google::protobuf::util::MessageToJsonString(message, &encoded, options).ok()) {
      throw std::runtime_error("Could not encode Gazebo collision component");
    }
    writeRecord(envelope, encoded);
  }

  void writeRecord(const Json & envelope, const std::string & message)
  {
    auto line = envelope.dump();
    line.pop_back();
    line += ",\"msg\":" + message + "}\n";
    output_ << line;
  }

  std::ofstream output_;
  bool payload_native_ = false;
  int64_t next_payload_discovery_ns_ = 0;
  rclcpp::Context::SharedPtr contact_context_;
  rclcpp::Node::SharedPtr contact_node_;
  std::array<PayloadSensor, payload_names.size()> payloads_{};
  std::vector<AuditSensor> sensors_;
  std::array<Entity, 2> fingers_{gz::sim::kNullEntity, gz::sim::kNullEntity};
  const std::array<const char *, 2> finger_names_{left_finger, right_finger};
  std::array<Entity, 6> arm_{
    gz::sim::kNullEntity, gz::sim::kNullEntity, gz::sim::kNullEntity,
    gz::sim::kNullEntity, gz::sim::kNullEntity, gz::sim::kNullEntity};
  unsigned int expected_sensors_ = 0;
  int64_t next_discovery_ns_ = 0;
  int64_t next_joint_discovery_ns_ = 0;
  int64_t next_joint_sample_ns_ = 0;
};
}  // namespace mie1075

GZ_ADD_PLUGIN(mie1075::NativePhysicalEvidence, gz::sim::System,
  gz::sim::ISystemConfigure, gz::sim::ISystemPostUpdate)
