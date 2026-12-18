#include <gtest/gtest.h>
#include "pick_place_orchestrator/perception_acquire.hpp"
#include <nlohmann/json.hpp>
#include <thread>
using namespace pick_place_orchestrator;
TEST(Stage3Contract, RejectUnsafeThenAcceptFreshConsistentTarget){
 int argc=0;char **argv=nullptr;rclcpp::init(argc,argv);
 auto node=std::make_shared<rclcpp::Node>("stage3_contract_test");
 BT::NodeConfig cfg;cfg.blackboard=BT::Blackboard::create();cfg.blackboard->set("node",node);cfg.input_ports["target_class"]="yellow_cylinder";cfg.input_ports["output_frame"]="base_link";cfg.output_ports["target_pose"]="{target}";
 PerceptionAcquire acquire("acquire",cfg);auto pub=node->create_publisher<std_msgs::msg::String>("/perception/result",10);
 auto feed=[&](std::string cls,std::string frame,double age,double confidence){
  builtin_interfaces::msg::Time stamp=node->now()-rclcpp::Duration::from_seconds(age);
  nlohmann::json j={{"success",true},{"status","OK"},{"requested_class",cls},{"detected_class",cls},{"candidate_count",1},{"confidence",confidence},{"frame_id",frame},{"position",{.8,0.,.8}},{"observation_stamp",{{"sec",stamp.sec},{"nanosec",stamp.nanosec}}}};
  std_msgs::msg::String message;message.data=j.dump();pub->publish(message);
  for(int k=0;k<5;k++){rclcpp::spin_some(node);std::this_thread::sleep_for(std::chrono::milliseconds(10));}
  return acquire.onRunning();
 };
 acquire.onStart();std::this_thread::sleep_for(std::chrono::milliseconds(100));
 EXPECT_EQ(feed("blue_box","base_link",0.,.99),BT::NodeStatus::RUNNING);
 EXPECT_EQ(feed("yellow_cylinder","base_link",2.,.99),BT::NodeStatus::RUNNING);
 EXPECT_EQ(feed("yellow_cylinder","unexpected_frame",0.,.99),BT::NodeStatus::RUNNING);
 EXPECT_EQ(feed("yellow_cylinder","base_link",0.,.1),BT::NodeStatus::RUNNING);
 EXPECT_EQ(feed("yellow_cylinder","base_link",0.,.99),BT::NodeStatus::RUNNING);
 EXPECT_EQ(feed("yellow_cylinder","base_link",0.,.99),BT::NodeStatus::RUNNING);
 EXPECT_EQ(feed("yellow_cylinder","base_link",0.,.99),BT::NodeStatus::SUCCESS);
 geometry_msgs::msg::PoseStamped accepted;ASSERT_TRUE(cfg.blackboard->get("target",accepted));EXPECT_EQ(accepted.header.frame_id,"base_link");EXPECT_NEAR(accepted.pose.position.x,.8,1e-9);
 rclcpp::shutdown();
}
