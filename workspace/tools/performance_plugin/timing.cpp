// Read-only timing probes loaded immediately before/after Physics at priority0.
// No ECM reads/writes, motion requests, physics changes or per-step disk writes.
#include <gz/sim/System.hh>
#include <gz/plugin/Register.hh>
#include <chrono>
#include <ctime>
#include <fstream>
#include <filesystem>
#include <cstdlib>
#include <cmath>
namespace stage4 {
using Clock=std::chrono::steady_clock;
static Clock::time_point before;
static double cpuBefore=0,wallSum=0,cpuSum=0,maximum=0;
static uint64_t count=0,lastIteration=0;
static double Cpu(){timespec t{};clock_gettime(CLOCK_THREAD_CPUTIME_ID,&t);return t.tv_sec+t.tv_nsec*1e-9;}
class PhysicsBefore:public gz::sim::System,public gz::sim::ISystemUpdate {
 public:void Update(const gz::sim::UpdateInfo &i,gz::sim::EntityComponentManager &) override {
  if(i.paused)return;before=Clock::now();cpuBefore=Cpu();lastIteration=i.iterations;
 }
};
class PhysicsAfter:public gz::sim::System,public gz::sim::ISystemUpdate {
 public:void Update(const gz::sim::UpdateInfo &i,gz::sim::EntityComponentManager &) override {
  if(i.paused||i.iterations!=lastIteration)return;
  double wall=std::chrono::duration<double>(Clock::now()-before).count();
  wallSum+=wall;cpuSum+=Cpu()-cpuBefore;maximum=std::max(maximum,wall);++count;
  if(count%1000)return;
  const char *path=std::getenv("GRASP_EVIDENCE");
  const char *allowed=std::getenv("MIE1075_EVIDENCE_ROOT");
  if(!path||!allowed)return;
  std::error_code error;
  const auto root=std::filesystem::canonical(path,error);
  if(error)return;
  const auto campaign=std::filesystem::canonical(allowed,error);
  if(error)return;
  const auto relative=root.lexically_relative(campaign);
  if(relative.empty()||relative=="."||*relative.begin()=="..")return;
  std::ofstream f(root/"physics_profile.jsonl",std::ios::app);
  f<<"{\"iteration\":"<<i.iterations<<",\"sim\":"<<std::chrono::duration<double>(i.simTime).count()
   <<",\"samples\":1000,\"mean_update_wall_us\":"<<wallSum/1000*1e6
   <<",\"mean_update_thread_cpu_us\":"<<cpuSum/1000*1e6<<",\"max_update_wall_us\":"<<maximum*1e6<<"}\n";
  wallSum=cpuSum=maximum=0;
 }
};
}
GZ_ADD_PLUGIN(stage4::PhysicsBefore,gz::sim::System,gz::sim::ISystemUpdate)
GZ_ADD_PLUGIN(stage4::PhysicsAfter,gz::sim::System,gz::sim::ISystemUpdate)
