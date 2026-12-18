#pragma once

#include <algorithm>
#include <atomic>
#include <chrono>
#include <future>
#include <memory>
#include <mutex>

#include <moveit/move_group_interface/move_group_interface.hpp>
#include <nlohmann/json.hpp>
#include <rclcpp_action/rclcpp_action.hpp>

namespace pick_place_orchestrator
{
using ExecutionClock = std::chrono::steady_clock;

template<class Handle>
struct ExecutionRequest
{
  std::mutex mutex;
  typename Handle::SharedPtr goal;
  bool retired{false};
  bool cancelled{false};

  typename Handle::SharedPtr update(bool retire, const typename Handle::SharedPtr & acknowledged={})
  {
    std::lock_guard<std::mutex> lock(mutex);
    if(acknowledged)goal=acknowledged;
    retired=retired||retire;
    if(!retired||!goal||cancelled)return {};
    cancelled=true;
    return goal;
  }
};

template<class Client>
void requestExecutionCancellation(const std::weak_ptr<Client> & owner,
    const typename Client::GoalHandle::SharedPtr & handle, const rclcpp::Logger & logger,
    const char * label)
{
  if(!handle)return;
  if(auto client=owner.lock()){
    const auto identity=rclcpp_action::to_string(handle->get_goal_id());
    try{
      (void)client->async_cancel_goal(handle,[logger,identity,label](const auto & reply){
        RCLCPP_INFO(logger,"%s cancellation %s status %d goals %zu",label,identity.c_str(),
            int(reply->return_code),reply->goals_canceling.size());
      });
    }catch(const std::exception & error){
      RCLCPP_WARN(logger,"%s cancellation unavailable %s %s",label,identity.c_str(),error.what());
    }
    client->stop_callbacks(handle);
  }
}

template<class Action>
moveit::core::MoveItErrorCode runBoundedAction(
    const rclcpp::Node::SharedPtr & node,
    const std::shared_ptr<rclcpp_action::Client<Action>> & client,
    const typename Action::Goal & goal,const std::atomic_bool & halt,
    std::atomic_bool & unresolved,const char * label,
    const ExecutionClock::duration budget=std::chrono::seconds(45),
    std::shared_ptr<typename Action::Result> * captured_result=nullptr)
{
  using Client=rclcpp_action::Client<Action>;
  using Handle=rclcpp_action::ClientGoalHandle<Action>;
  using Error=moveit::core::MoveItErrorCode;
  using namespace std::chrono_literals;
  if(captured_result)captured_result->reset();
  const auto started=ExecutionClock::now(), deadline=started+budget;
  const auto logger=node->get_logger();
  const auto request_id=std::chrono::duration_cast<std::chrono::nanoseconds>(started.time_since_epoch()).count();
  auto trace=[node,logger,request_id,started,label](const char * event,const typename Handle::SharedPtr & handle,int code=0){
    const nlohmann::json row={{"event",event},{"request_id",request_id},
        {"uuid",handle?rclcpp_action::to_string(handle->get_goal_id()):""},
        {"ros_ns",node->now().nanoseconds()},{"wall_s",std::chrono::duration<double>(ExecutionClock::now()-started).count()},
        {"code",code}};
    RCLCPP_INFO(logger,"%s %s",label,row.dump().c_str());
  };
  if(unresolved.load()||halt.load()||!client->action_server_is_ready()){
    trace("not_sent",{});
    return Error::FAILURE;
  }
  auto state=std::make_shared<ExecutionRequest<Handle>>();
  const auto owner=std::weak_ptr<Client>(client);
  typename Client::SendGoalOptions options;
  options.goal_response_callback=[state,owner,trace,logger,label](const auto & handle){
    trace("ack_callback",handle);
    requestExecutionCancellation(owner,state->update(false,handle),logger,label);
  };
  const auto ready=[&](auto & future){
    while(!halt.load()&&ExecutionClock::now()<deadline){
      if(future.wait_until(std::min(deadline,ExecutionClock::now()+20ms))==std::future_status::ready)
        return !halt.load()&&ExecutionClock::now()<deadline;
    }
    return false;
  };
  typename Handle::SharedPtr handle;
  try{
    trace("send",{});
    auto ack=client->async_send_goal(goal,options);
    if(!ready(ack)){
      unresolved.store(true);
      requestExecutionCancellation(owner,state->update(true),logger,label);
      trace("ack_deadline_or_halt",{});
      return Error::TIMED_OUT;
    }
    handle=ack.get();
    if(!handle){
      trace("rejected",{});
      return Error::FAILURE;
    }
    trace("request_result",handle);
    auto future=client->async_get_result(handle);
    if(!ready(future)){
      unresolved.store(true);
      requestExecutionCancellation(owner,state->update(true,handle),logger,label);
      trace("result_deadline_or_halt",handle);
      return Error::TIMED_OUT;
    }
    const auto reply=future.get();
    const int result_code=reply.result?reply.result->error_code.val:0;
    trace("result_received",handle,int(reply.code));
    if(reply.goal_id!=handle->get_goal_id()||reply.code==rclcpp_action::ResultCode::UNKNOWN||!reply.result){
      unresolved.store(true);
      trace("unresolved_result",handle,result_code);
      return Error::FAILURE;
    }
    if(captured_result)*captured_result=reply.result;
    if(reply.code!=rclcpp_action::ResultCode::SUCCEEDED || result_code!=Error::SUCCESS){
      trace("execution_failure",handle,result_code);
      return Error::FAILURE;
    }
    trace("execution_confirmed",handle,result_code);
    return Error::SUCCESS;
  }catch(const std::exception & error){
    unresolved.store(true);
    requestExecutionCancellation(owner,state->update(true,handle),logger,label);
    RCLCPP_WARN(logger,"%s transport error: %s",label,error.what());
    trace("transport_error",handle);
    return Error::FAILURE;
  }
}
}
