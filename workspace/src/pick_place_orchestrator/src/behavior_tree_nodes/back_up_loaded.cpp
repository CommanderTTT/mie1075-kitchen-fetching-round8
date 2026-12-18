#include "pick_place_orchestrator/tree_callback_lifetime.hpp"
#include "pick_place_orchestrator/evidence_paths.hpp"
#include "pick_place_orchestrator/back_up_loaded.hpp"
#include "pick_place_orchestrator/kitchen_payload.hpp"
#include <nlohmann/json.hpp>
#include <fstream>
#include <filesystem>
namespace pick_place_orchestrator {
BackUpLoaded::BackUpLoaded(const std::string &name,const BT::NodeConfig &cfg):BT::StatefulActionNode(name,cfg),node_(cfg.blackboard->get<rclcpp::Node::SharedPtr>("node")){
 client_=rclcpp_action::create_client<Action>(node_,"backup");contacts_=node_->create_subscription<ros_gz_interfaces::msg::Contacts>("/stage3/contacts",rclcpp::SensorDataQoS(),treeCallback<ros_gz_interfaces::msg::Contacts::SharedPtr>(this->config().blackboard,[this](ros_gz_interfaces::msg::Contacts::SharedPtr m){const auto expected=kitchenPayload(node_).contact_name;bool left=false,right=false;for(const auto &c:m->contacts){const auto names=c.collision1.name+" "+c.collision2.name;if(names.find(expected)==std::string::npos||c.positions.empty())continue;left|=names.find("finger_left")!=std::string::npos;right|=names.find("finger_right")!=std::string::npos;}if(left&&right){std::lock_guard<std::mutex> lock(mutex_);contact_=rclcpp::Time(m->header.stamp);}}));
}
BT::NodeStatus BackUpLoaded::onStart(){distance_=getInput<double>("distance").value();speed_=getInput<double>("speed").value();if(!std::isfinite(distance_)||distance_<=0.||distance_>.25||!std::isfinite(speed_)||speed_<=0.||speed_>.08)return BT::NodeStatus::FAILURE;handle_.reset();goal_={};result_={};start_=node_->now();updateBlackboardFeedback(config().blackboard,"PLACE_PHASE","LOADED_PICKUP_CLEARANCE",8);if(!client_->wait_for_action_server(std::chrono::seconds(2)))return BT::NodeStatus::FAILURE;Action::Goal request;request.target.x=distance_;request.speed=speed_;request.time_allowance.sec=20;goal_=client_->async_send_goal(request);return BT::NodeStatus::RUNNING;}
BT::NodeStatus BackUpLoaded::onRunning(){
 {std::lock_guard<std::mutex> lock(mutex_);const double age=(node_->now()-contact_).seconds();if(!std::isfinite(age)||age<-.020||age>.5){onHalted();reportFailure(config().blackboard,"Loaded backup lost fresh bilateral contact",8);return BT::NodeStatus::FAILURE;}}
 if((node_->now()-start_).seconds()>25.){onHalted();reportFailure(config().blackboard,"Loaded backup deadline",8);return BT::NodeStatus::FAILURE;}
 if(!handle_&&goal_.valid()&&goal_.wait_for(std::chrono::seconds(0))==std::future_status::ready){handle_=goal_.get();if(!handle_){reportFailure(config().blackboard,"Nav2 backup goal rejected",8);return BT::NodeStatus::FAILURE;}result_=client_->async_get_result(handle_);}
 if(result_.valid()&&result_.wait_for(std::chrono::seconds(0))==std::future_status::ready){const auto result=result_.get();const bool success=result.code==rclcpp_action::ResultCode::SUCCEEDED&&result.result&&result.result->error_code==0;if(const char *path=std::getenv("GRASP_EVIDENCE")){auto root=std::filesystem::weakly_canonical(path);if(isWorkspaceEvidencePath(root))std::ofstream(root/"loaded_backup.json")<<nlohmann::json({{"success",success},{"distance_m",distance_},{"speed_m_s",speed_},{"collision_checking","existing Nav2 BackUp behavior, no bypass"},{"error_code",result.result?int(result.result->error_code):-1},{"ros_elapsed_s",(node_->now()-start_).seconds()}}).dump(2);}if(!success)reportFailure(config().blackboard,"Collision-checked Nav2 backup failed",8);return success?BT::NodeStatus::SUCCESS:BT::NodeStatus::FAILURE;}return BT::NodeStatus::RUNNING;
}
void BackUpLoaded::onHalted(){if(handle_)client_->async_cancel_goal(handle_);}
}
