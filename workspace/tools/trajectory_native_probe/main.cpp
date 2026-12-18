#include <joint_trajectory_controller/trajectory.hpp>
#include <iostream>
#include <iomanip>
int main(){
 joint_trajectory_controller::Trajectory t;
 trajectory_msgs::msg::JointTrajectoryPoint a,b,o;
 a.positions={.2};a.velocities={.15};a.accelerations={-.1};
 b.positions={.8};b.velocities={-.05};b.accelerations={.2};
 std::cout<<std::setprecision(17)<<"seconds,position,velocity,acceleration\n";
 for(int i=0;i<=100;++i){double seconds=i*.02;t.interpolate_between_points(rclcpp::Time(0,0,RCL_ROS_TIME),a,rclcpp::Time(2,0,RCL_ROS_TIME),b,rclcpp::Time(int64_t(seconds*1e9),RCL_ROS_TIME),o);std::cout<<seconds<<","<<o.positions[0]<<","<<o.velocities[0]<<","<<o.accelerations[0]<<"\n";}
}
