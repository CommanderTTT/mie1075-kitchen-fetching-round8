#include "pick_place_orchestrator/tree_callback_lifetime.hpp"
#include "pick_place_orchestrator/kitchen_payload.hpp"
#include "pick_place_orchestrator/perception_acquire.hpp"
#include <nlohmann/json.hpp>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <cmath>
#include <chrono>
#include <cstdlib>
#include <optional>
#include <string_view>
namespace pick_place_orchestrator {
namespace {
int64_t acquisitionSteadyNs()
{
  return std::chrono::duration_cast<std::chrono::nanoseconds>(
    std::chrono::steady_clock::now().time_since_epoch()).count();
}
}
PerceptionAcquire::PerceptionAcquire(const std::string &name,const BT::NodeConfig &cfg):
 BT::StatefulActionNode(name,cfg),node_(cfg.blackboard->get<rclcpp::Node::SharedPtr>("node")),transforms_(missionTransforms(cfg.blackboard,node_->get_clock())),start_(0,0,RCL_ROS_TIME),last_stamp_(0,0,RCL_ROS_TIME) {
 const char *fresh_observation=std::getenv("MIE1075_R5_FRESH_OBSERVATION");
 if(fresh_observation && std::string_view(fresh_observation)=="1"){
  observation_callbacks_=node_->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive,false);
 }else{
  subscribeToResults();
 }
 request_=node_->create_publisher<std_msgs::msg::String>("/perception/request",10);
 accepted_=node_->create_publisher<geometry_msgs::msg::PoseStamped>("/stage3/accepted_target",10);
}
void PerceptionAcquire::subscribeToResults(){
 rclcpp::SubscriptionOptions options;
 options.callback_group=observation_callbacks_;
 auto qos=rclcpp::QoS(rclcpp::KeepLast(observation_callbacks_?3:10));
 if(observation_callbacks_)qos.best_effort();
 const auto topic=observation_callbacks_?"/perception/result_fresh":"/perception/result";
 sub_=node_->create_subscription<std_msgs::msg::String>(topic,qos,treeCallback<std_msgs::msg::String::SharedPtr>(this->config().blackboard,[this](std_msgs::msg::String::SharedPtr m){std::lock_guard<std::mutex> lock(mutex_);latest_=m->data;
  received_steady_ns_=acquisitionSteadyNs();
  received_ros_ns_=node_->now().nanoseconds();
  ++received_sequence_;
  if(buffered_close_){
   buffered_observations_.push_back({m->data,received_sequence_,received_steady_ns_,received_ros_ns_});
   while(buffered_observations_.size()>6)buffered_observations_.pop_front();
  }
 }),options);
}
void PerceptionAcquire::stopObservationDispatcher(){
 if(!observation_executor_)return;
 observation_stop_=true;
 if(observation_thread_.joinable())observation_thread_.join();
 sub_.reset();
 observation_executor_.reset();
}
PerceptionAcquire::~PerceptionAcquire(){
 stopObservationDispatcher();
}
BT::PortsList PerceptionAcquire::providedPorts(){return {BT::InputPort<std::string>("target_class","yellow_cylinder"),BT::InputPort<std::string>("detector_route",std::string(""),"Explicit stage-specific detector; no automatic fallback"),BT::InputPort<std::string>("output_frame","base_link"),BT::InputPort<geometry_msgs::msg::PoseStamped>("reference_pose"),BT::InputPort<double>("reference_tolerance",.035,"Maximum observed target displacement after preflight"),BT::OutputPort<geometry_msgs::msg::PoseStamped>("target_pose")};}
void PerceptionAcquire::startRequest(){
 start_=node_->now();
 last_stamp_=rclcpp::Time(0,0,RCL_ROS_TIME);
 consistent_=0;
 timing_rejections_=0;
 last_trace_sequence_=0;
 reason_="no observation";
 {
  std::lock_guard<std::mutex> lock(mutex_);
  buffered_observations_.clear();
 }
 std_msgs::msg::String msg;
 msg.data=getInput<std::string>("target_class").value();
 const auto route=getInput<std::string>("detector_route").value();
 request_id_=std::to_string(start_.nanoseconds())+"_"+msg.data+"_"+route;
 if(!route.empty())msg.data=nlohmann::json({{"class",msg.data},{"route",route},{"request_id",request_id_}}).dump();
 request_->publish(msg);
}

BT::NodeStatus PerceptionAcquire::onStart(){
 const char *old_option=std::getenv("MIE1075_R4_CLOSE_FRESH_REOBSERVE");
 const char *new_option=std::getenv("MIE1075_R5_FRESH_OBSERVATION");
 const bool fresh_window=new_option && std::string_view(new_option)=="1";
 const bool inherited_close=old_option && std::string_view(old_option)=="1" &&
   config().input_ports.count("reference_pose");
 {
  std::lock_guard<std::mutex> lock(mutex_);
  buffered_close_=(inherited_close || fresh_window) &&
    getInput<std::string>("target_class").value()=="tea_box";
 }
 request_retries_=0;
 if(observation_callbacks_){
  subscribeToResults();
  observation_executor_=std::make_unique<rclcpp::executors::SingleThreadedExecutor>();
  observation_executor_->add_callback_group(observation_callbacks_,node_->get_node_base_interface());
  observation_stop_=false;
  observation_thread_=std::thread([this](){
   while(!observation_stop_ && rclcpp::ok()) observation_executor_->spin_once(std::chrono::milliseconds(30));
  });
 }
 startRequest();
 return BT::NodeStatus::RUNNING;
}

void PerceptionAcquire::onHalted(){
 stopObservationDispatcher();
 std::lock_guard<std::mutex> lock(mutex_);
 buffered_close_=false;
 buffered_observations_.clear();
}

BT::NodeStatus PerceptionAcquire::onRunning(){
 if((node_->now()-start_).seconds()>12){
  if(buffered_close_ && request_retries_==0 && timing_rejections_>0){
   RCLCPP_INFO(node_->get_logger(),"R5_SOURCE_TIME_REOBSERVE previous_request=%s timing_rejections=%u source_freshness_s=0.5",
     request_id_.c_str(),timing_rejections_);
   ++request_retries_;
   startRequest();
   return BT::NodeStatus::RUNNING;
  }
  stopObservationDispatcher();
  reportFailure(config().blackboard,"Stage3 perception rejected: "+reason_,4);
  return BT::NodeStatus::FAILURE;
 }
 // Drop an expired backlog within the same tick instead of consuming one
 // obsolete observation every 100 ms while recent results age behind it.
 const auto dequeue_now_ns=node_->now().nanoseconds();
 for(unsigned checked=0; checked<6; ++checked){
 std::string text;
 uint64_t sequence;
 int64_t receive_steady_ns,receive_ros_ns;
 {
  std::lock_guard<std::mutex> lock(mutex_);
  if(buffered_close_){
   if(buffered_observations_.empty())return BT::NodeStatus::RUNNING;
   const auto &item=buffered_observations_.front();
   text=item.text;
   sequence=item.sequence;
   receive_steady_ns=item.receive_steady_ns;
   receive_ros_ns=item.receive_ros_ns;
  }else{
   text=latest_;
   sequence=received_sequence_;
   receive_steady_ns=received_steady_ns_;
   receive_ros_ns=received_ros_ns_;
  }
 }
 const auto retire=[&](){
  if(!buffered_close_)return;
  std::lock_guard<std::mutex> lock(mutex_);
  if(!buffered_observations_.empty() && buffered_observations_.front().sequence==sequence){
   buffered_observations_.pop_front();
  }
 };
 const auto trace_this_message=sequence!=0 && sequence!=last_trace_sequence_;
 const auto decision_ros_ns=node_->now().nanoseconds();
 int64_t source_ns=-1, producer_steady_ns=-1;
 std::string incoming_request,incoming_status;
 const auto trace=[&](const char *result) {
  const std::string_view decision=result;
  if(sequence==0 || (!trace_this_message && decision!="acquired" &&
    decision!="consistent_frame"))return;
  last_trace_sequence_=sequence;
  RCLCPP_INFO(node_->get_logger(),
    "STAGE3_OBSERVATION request=%s message_request=%s stage=%s seq=%llu source_ns=%lld "
    "receive_ros_ns=%lld decision_ros_ns=%lld receive_steady_ns=%lld decision_steady_ns=%lld "
    "producer_steady_ns=%lld perception_status=%s consistent=%d result=%s",
    request_id_.c_str(),incoming_request.c_str(),config().input_ports.count("reference_pose")?"close":"initial",
    static_cast<unsigned long long>(sequence),static_cast<long long>(source_ns),
    static_cast<long long>(receive_ros_ns),static_cast<long long>(decision_ros_ns),
    static_cast<long long>(receive_steady_ns),static_cast<long long>(acquisitionSteadyNs()),
    static_cast<long long>(producer_steady_ns),incoming_status.c_str(),consistent_,result);
 };
 try {
  auto j=nlohmann::json::parse(text);
  incoming_request=j.value("request_id",std::string());
  incoming_status=j.value("status",std::string());
  producer_steady_ns=j.value("producer_steady_ns",int64_t{-1});
  auto cls=getInput<std::string>("target_class").value();
  if(cls!="yellow_cylinder"&&(!kitchenPayload(node_).enabled||cls!=kitchenPayload(node_).target_class))throw std::runtime_error("unsupported grasp class");
  auto route=getInput<std::string>("detector_route").value();if(!route.empty()&&(j.value("detector_route",std::string())!=route||j.value("request_id",std::string())!=request_id_))throw std::runtime_error("wrong detector/request association");
  if(!j.at("success").get<bool>()||j.at("status")!="OK")throw std::runtime_error("invalid detection");
  if(j.at("requested_class")!=cls||j.at("detected_class")!=cls||j.at("candidate_count")!=1)throw std::runtime_error("class/association mismatch");
  if(kitchenPayload(node_).enabled&&!j.value("kitchen_scene_ready",false))throw std::runtime_error("unselected object collision scene not observed/synchronized");
  double confidence=j.at("confidence");if(!std::isfinite(confidence)||confidence<.65||confidence>1)throw std::runtime_error("confidence rejected");
  auto s=j.at("observation_stamp");int64_t sec=s.at("sec");uint32_t nsec=s.at("nanosec");
  if(sec<0||nsec>=1000000000)throw std::runtime_error("invalid timestamp");
  rclcpp::Time stamp(sec,nsec,RCL_ROS_TIME);source_ns=stamp.nanoseconds();
  double age=static_cast<double>(dequeue_now_ns-stamp.nanoseconds())/1e9;if(age<0||age>.5||stamp<start_){
   ++timing_rejections_;
   throw std::runtime_error("stale/future/pre-request detection");
  }
  if(stamp<=last_stamp_){retire();trace("non_increasing_source_timestamp");return BT::NodeStatus::RUNNING;}
  if(j.at("frame_id")!="base_link")throw std::runtime_error("unexpected input frame");
  geometry_msgs::msg::PoseStamped input;input.header.frame_id="base_link";input.header.stamp=stamp;
  input.pose.position.x=j.at("position").at(0);input.pose.position.y=j.at("position").at(1);input.pose.position.z=j.at("position").at(2);input.pose.orientation.w=1;if(kitchenPayload(node_).shape=="box"){if(!j.value("orientation_valid",false))throw std::runtime_error("cuboid yaw unobservable");auto q=j.at("orientation");input.pose.orientation.x=q.at(0);input.pose.orientation.y=q.at(1);input.pose.orientation.z=q.at(2);input.pose.orientation.w=q.at(3);double norm=std::sqrt(input.pose.orientation.x*input.pose.orientation.x+input.pose.orientation.y*input.pose.orientation.y+input.pose.orientation.z*input.pose.orientation.z+input.pose.orientation.w*input.pose.orientation.w);if(!std::isfinite(norm)||std::abs(norm-1.)>.001)throw std::runtime_error("invalid cuboid quaternion");}
  auto &p=input.pose.position;
  if(!std::isfinite(p.x)||!std::isfinite(p.y)||!std::isfinite(p.z)||std::hypot(p.x,p.y)>1.4||std::hypot(p.x,p.y)<.2||p.z<.45||p.z>1.)throw std::runtime_error("outside local grasp envelope");
  const auto output=getInput<std::string>("output_frame").value();geometry_msgs::msg::PoseStamped observed=input;
  std::optional<geometry_msgs::msg::TransformStamped> source_tf;
  if(output!="base_link"){
   if(buffered_close_){
    if(!transforms_->buffer.canTransform(output,"base_link",stamp,tf2::durationFromSec(0.))){
     if(trace_this_message)++timing_rejections_;
     reason_="waiting for matching source-time transform";
     trace("await_exact_source_tf");
     return BT::NodeStatus::RUNNING;
    }
    source_tf=transforms_->buffer.lookupTransform(output,"base_link",stamp,tf2::durationFromSec(0.));
    tf2::doTransform(input,observed,*source_tf);
    observed.header.stamp=stamp;
    if((node_->now()-stamp).seconds()>.5){
     ++timing_rejections_;
     throw std::runtime_error("source-time observation expired while evaluating transform");
    }
   }else{
    observed=transforms_->buffer.transform(input,output,tf2::durationFromSec(.1));
   }
  }
  geometry_msgs::msg::PoseStamped reference;
  if(getInput("reference_pose",reference)) {
   if(reference.header.frame_id!=observed.header.frame_id ||
      std::sqrt(std::pow(reference.pose.position.x-observed.pose.position.x,2)+std::pow(reference.pose.position.y-observed.pose.position.y,2)+std::pow(reference.pose.position.z-observed.pose.position.z,2))>getInput<double>("reference_tolerance").value())throw std::runtime_error("target changed since preflight");
  }
  if(consistent_ && std::hypot(observed.pose.position.x-previous_.pose.position.x,observed.pose.position.y-previous_.pose.position.y)>.02){consistent_=0;throw std::runtime_error("unstable target association");}
  if(consistent_ && std::abs(observed.pose.position.z-previous_.pose.position.z)>.02){consistent_=0;throw std::runtime_error("unstable target height");}
  if(observation_executor_ && (node_->now()-stamp).seconds()>.5){
   ++timing_rejections_;
   throw std::runtime_error("source-time observation expired before consistency check");
  }
  retire();previous_=observed;last_stamp_=stamp;if(++consistent_<3){trace("consistent_frame");return BT::NodeStatus::RUNNING;}
  geometry_msgs::msg::PoseStamped base; base.header=observed.header;base.pose.orientation.w=1;
  if(output!="base_link") {auto tf=source_tf?*source_tf:transforms_->buffer.lookupTransform(output,"base_link",stamp,tf2::durationFromSec(.1));base.pose.position.x=tf.transform.translation.x;base.pose.position.y=tf.transform.translation.y;base.pose.position.z=tf.transform.translation.z;base.pose.orientation=tf.transform.rotation;}
  config().blackboard->set("optimized_pick_base_pose",base);
  setOutput("target_pose",observed);accepted_->publish(observed);
  RCLCPP_INFO(node_->get_logger(),"Stage3 accepted %s observation %.9f: [%.5f %.5f %.5f] %s confidence %.3f",cls.c_str(),stamp.seconds(),observed.pose.position.x,observed.pose.position.y,observed.pose.position.z,output.c_str(),confidence);
  trace("acquired");
  stopObservationDispatcher();
  return BT::NodeStatus::SUCCESS;
 } catch(const std::exception &e){
  retire();reason_=e.what();trace(reason_.c_str());
  const bool unmatchable=incoming_request!=request_id_ || incoming_status!="OK";
  const bool expired=source_ns>=0 && (source_ns<start_.nanoseconds() ||
    dequeue_now_ns-source_ns>500000000LL);
  if(!observation_executor_ || !buffered_close_ || (!unmatchable && !expired)){
    return BT::NodeStatus::RUNNING;
  }
 }
 }
 return BT::NodeStatus::RUNNING;
}
}
