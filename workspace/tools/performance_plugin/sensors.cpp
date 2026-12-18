// Native subscriber avoids Python conversion of megabyte Image.data arrays.
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <nlohmann/json.hpp>
#include <chrono>
#include <fstream>
#include <filesystem>
#include <set>
#include <mutex>
#include <gz/transport/Node.hh>
#include <gz/msgs/image.pb.h>
#include <algorithm>
using C=std::chrono::steady_clock;
struct Counter {uint64_t count=0;double firstWall=0,lastWall=0;int64_t firstStamp=0,lastStamp=0;std::set<int64_t> stamps;};
class SensorCounter:public rclcpp::Node {
 C::time_point start=C::now();std::map<std::string,Counter> counts;
 std::vector<rclcpp::SubscriptionBase::SharedPtr> subs;nlohmann::json details;std::mutex mutex;gz::transport::Node gz;
 public:SensorCounter():Node("stage4_native_sensor_counter") {
  gz.Subscribe("/wrist_camera/image",&SensorCounter::OnRgb,this);gz.Subscribe("/wrist_camera/depth_image",&SensorCounter::OnDepth,this);
  for(auto topic:{"/wrist_camera/image","/wrist_camera/depth_image"})subs.push_back(create_subscription<sensor_msgs::msg::Image>(topic,rclcpp::SensorDataQoS(),[this,topic](sensor_msgs::msg::Image::ConstSharedPtr m){details[topic]={{"width",m->width},{"height",m->height},{"encoding",m->encoding},{"frame_id",m->header.frame_id}};Count(topic,m->header.stamp);}));
  subs.push_back(create_subscription<sensor_msgs::msg::CameraInfo>("/wrist_camera/camera_info",rclcpp::SensorDataQoS(),[this](sensor_msgs::msg::CameraInfo::ConstSharedPtr m){Count("/wrist_camera/camera_info",m->header.stamp);}));
  subs.push_back(create_subscription<sensor_msgs::msg::LaserScan>("/scan",rclcpp::SensorDataQoS(),[this](sensor_msgs::msg::LaserScan::ConstSharedPtr m){Count("/scan",m->header.stamp);}));
 }
 void OnRgb(const gz::msgs::Image&m){builtin_interfaces::msg::Time t;t.sec=m.header().stamp().sec();t.nanosec=m.header().stamp().nsec();Count("gz:/wrist_camera/image",t);}
 void OnDepth(const gz::msgs::Image&m){builtin_interfaces::msg::Time t;t.sec=m.header().stamp().sec();t.nanosec=m.header().stamp().nsec();Count("gz:/wrist_camera/depth_image",t);}
 void Count(const std::string &topic,const builtin_interfaces::msg::Time &stamp){
  if(std::chrono::duration<double>(C::now()-start).count()<30)return;std::lock_guard<std::mutex> guard(mutex);
  auto &c=counts[topic];double wall=std::chrono::duration<double>(C::now().time_since_epoch()).count();int64_t st=int64_t(stamp.sec)*1000000000+stamp.nanosec;
  if(!c.count){c.firstWall=wall;c.firstStamp=st;}++c.count;c.lastWall=wall;c.lastStamp=st;c.stamps.insert(st);
 }
 void Save(const std::string &file){std::lock_guard<std::mutex> guard(mutex);nlohmann::json j;for(auto &[name,c]:counts){j["rates"][name]={{"messages",c.count},{"wall_hz",(c.count-1)/(c.lastWall-c.firstWall)},{"sim_hz",double(c.count-1)/((c.lastStamp-c.firstStamp)*1e-9)}};}
  std::vector<int64_t> matched;auto&a=counts["/wrist_camera/image"].stamps;auto&b=counts["/wrist_camera/depth_image"].stamps;std::set_intersection(a.begin(),a.end(),b.begin(),b.end(),std::back_inserter(matched));j["rgb_depth_equal_stamp_count"]=matched.size();j["details"]=details;j["measurement"]="native C++ SensorDataQoS subscriber, no Image.data materialization in Python;30wallsecond warmup";
  std::ofstream f(file+".tmp");f<<j.dump(2)<<std::endl;f.close();std::filesystem::rename(file+".tmp",file);
 }
};
int main(int argc,char**argv){if(argc!=2)return 2;rclcpp::init(argc,argv);auto node=std::make_shared<SensorCounter>();rclcpp::spin(node);node->Save(argv[1]);return 0;}
