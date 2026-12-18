#include <gz/plugin/Register.hh>
#include <gz/sim/System.hh>

#include <rclcpp/executors/single_threaded_executor.hpp>
#include <rclcpp/rclcpp.hpp>
#include <ros_gz_bridge/ros_gz_bridge.hpp>

#include <memory>
#include <string>
#include <thread>

namespace mie1075
{
class NativeSimulationClock : public gz::sim::System, public gz::sim::ISystemConfigure
{
public:
  ~NativeSimulationClock() override
  {
    if (executor_) {
      executor_->cancel();
    }
    if (worker_.joinable()) {
      worker_.join();
    }
    bridge_.reset();
    executor_.reset();
    if (context_ && context_->is_valid()) {
      context_->shutdown("Native clock plugin unloaded");
    }
  }

  void Configure(
    const gz::sim::Entity &, const std::shared_ptr<const sdf::Element> & sdf,
    gz::sim::EntityComponentManager &, gz::sim::EventManager &) override
  {
    context_ = std::make_shared<rclcpp::Context>();
    context_->init(0, nullptr);
    rclcpp::NodeOptions node_options;
    node_options.context(context_);
    node_options.arguments({"--ros-args", "-r", "__node:=r3_native_clock_bridge"});
    bridge_ = std::make_shared<ros_gz_bridge::RosGzBridge>(node_options);

    ros_gz_bridge::BridgeConfig stream;
    stream.gz_topic_name = sdf->Get<std::string>("source_topic");
    stream.gz_type_name = "gz.msgs.Clock";
    stream.ros_topic_name = "/clock";
    stream.ros_type_name = "rosgraph_msgs/msg/Clock";
    stream.direction = ros_gz_bridge::BridgeDirection::GZ_TO_ROS;
    stream.qos_profile = rclcpp::ClockQoS();
    bridge_->add_bridge(stream);

    rclcpp::ExecutorOptions executor_options;
    executor_options.context = context_;
    executor_ = std::make_unique<rclcpp::executors::SingleThreadedExecutor>(executor_options);
    executor_->add_node(bridge_);
    worker_ = std::thread([this] {executor_->spin();});
  }

private:
  rclcpp::Context::SharedPtr context_;
  std::shared_ptr<ros_gz_bridge::RosGzBridge> bridge_;
  std::unique_ptr<rclcpp::executors::SingleThreadedExecutor> executor_;
  std::thread worker_;
};
}
GZ_ADD_PLUGIN(mie1075::NativeSimulationClock, gz::sim::System, gz::sim::ISystemConfigure)
