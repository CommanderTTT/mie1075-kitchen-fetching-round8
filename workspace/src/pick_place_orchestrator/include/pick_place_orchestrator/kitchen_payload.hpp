#pragma once
#include <rclcpp/rclcpp.hpp>
#include <cmath>
#include <stdexcept>
#include <shape_msgs/msg/solid_primitive.hpp>
namespace pick_place_orchestrator {
struct KitchenPayload {
 bool enabled=false;double height=.4,radius=.03,supported_center=.585,width=.05,depth=.04,grasp_width=0.;std::string shape="cylinder";std::string target_class="yellow_cylinder",contact_name="workpiece";
};
inline KitchenPayload kitchenPayload(const rclcpp::Node::SharedPtr &node){
 KitchenPayload s;node->get_parameter_or("kitchen_objects_enabled",s.enabled,false);
 if(s.enabled){node->get_parameter("kitchen_target_class",s.target_class);node->get_parameter("kitchen_payload_height",s.height);node->get_parameter("kitchen_payload_radius",s.radius);node->get_parameter("kitchen_supported_center",s.supported_center);s.contact_name=s.target_class;node->get_parameter_or("kitchen_payload_shape",s.shape,std::string("cylinder"));node->get_parameter_or("kitchen_payload_width",s.width,.05);node->get_parameter_or("kitchen_payload_depth",s.depth,.04);node->get_parameter_or("kitchen_grasp_contact_width",s.grasp_width,0.);
 if((s.target_class!="mustard_bottle"&&s.target_class!="salt_jar"&&s.target_class!="tea_box")||!std::isfinite(s.height)||!std::isfinite(s.radius)||s.height<.1||s.height>.2||s.radius<.022||s.radius>(s.target_class=="tea_box"?.04:.03))throw std::runtime_error("Invalid kitchen payload specification");}
 if(s.enabled&&s.target_class=="tea_box"&&s.shape!="box")throw std::runtime_error("tea_box requires cuboid geometry");
 if(s.enabled&&s.shape=="box"&&(s.target_class!="tea_box"||s.width<=0||s.width>.06||s.depth<=0||s.depth>.06))throw std::runtime_error("Invalid cuboid dimensions");
 return s;
}
inline std::string payloadId(const rclcpp::Node::SharedPtr &node){
 return node->get_parameter_or<bool>("continuous_mode",false)?std::string("payload_")+kitchenPayload(node).target_class:std::string("target_payload");
}
inline shape_msgs::msg::SolidPrimitive kitchenPrimitive(const KitchenPayload &s){shape_msgs::msg::SolidPrimitive p;if(s.shape=="box"){p.type=p.BOX;p.dimensions={s.width,s.depth,s.height};}else{p.type=p.CYLINDER;p.dimensions={s.height,s.radius};}return p;}
inline double kitchenGraspWidth(const KitchenPayload &s){return s.shape=="box"?(s.grasp_width>0.?s.grasp_width:s.width):2*s.radius;}
}
