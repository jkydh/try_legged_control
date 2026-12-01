#include <colt_motor_hw/FourLegRuntime.h>
#include <ros/ros.h>
#include <sensor_msgs/JointState.h>
#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <map>
#include <memory>
#include <mutex>
#include <stdexcept>

namespace {
using namespace colt_motor_hw;
using Clock = FourLegRuntime::Clock;
const std::array<std::string,12> names{{"LF_HAA","LF_HFE","LF_KFE","LH_HAA","LH_HFE","LH_KFE",
                                        "RF_HAA","RF_HFE","RF_KFE","RH_HAA","RH_HFE","RH_KFE"}};
struct Shared {
  std::mutex mutex;
  std::array<double,12> q{},dq{},effort{},virtualTorque{};
  std::array<bool,12> virtualBrake{};
  Clock::time_point stateAt{}, commandAt{};
  std::uint64_t commandSequence=0;
  bool stateValid=false,commandValid=false;
};

bool reorder(const sensor_msgs::JointState& msg, bool state, std::array<double,12>& first,
             std::array<double,12>& second) {
  if (msg.header.stamp.isZero() || std::abs((ros::Time::now()-msg.header.stamp).toSec())>0.1 ||
      msg.name.size()!=12 || (state && (msg.position.size()!=12 || msg.velocity.size()!=12)) ||
      (!state && msg.effort.size()!=12)) return false;
  std::map<std::string,size_t> index;
  for(size_t i=0;i<12;++i) if(!index.emplace(msg.name[i],i).second) return false;
  for(size_t i=0;i<12;++i) {
    auto it=index.find(names[i]); if(it==index.end()) return false;
    first[i]=state ? msg.position[it->second] : msg.effort[it->second];
    second[i]=state ? msg.velocity[it->second] : 0.;
    if(!std::isfinite(first[i]) || !std::isfinite(second[i])) return false;
  }
  return true;
}

class Input {
 public:
  explicit Input(std::shared_ptr<Shared> data) : shared_(std::move(data)) {
    state_=nh_.subscribe("/colt/joint_states_preview",1,&Input::state,this,ros::TransportHints().tcpNoDelay());
    command_=nh_.subscribe("/colt/shadow_command",1,&Input::command,this,ros::TransportHints().tcpNoDelay());
  }
 private:
  void state(const sensor_msgs::JointState::ConstPtr& msg) {
    std::array<double,12> q,dq; if(!reorder(*msg,true,q,dq)) return;
    std::lock_guard<std::mutex> lock(shared_->mutex);
    shared_->q=q; shared_->dq=dq; shared_->stateAt=Clock::now(); shared_->stateValid=true;
  }
  void command(const sensor_msgs::JointState::ConstPtr& msg) {
    std::array<double,12> effort,unused; if(!reorder(*msg,false,effort,unused)) return;
    std::lock_guard<std::mutex> lock(shared_->mutex);
    shared_->effort=effort; shared_->commandAt=Clock::now(); shared_->commandValid=true; ++shared_->commandSequence;
  }
  std::shared_ptr<Shared> shared_;
  ros::NodeHandle nh_;
  ros::Subscriber state_,command_;
};

// This bus copies already-converted preview data; it has no serial descriptor.
// Torque writes are recorded in memory for inspection and cannot move motors.
class SimBus final : public RuntimeBus {
 public:
  SimBus(std::shared_ptr<Shared> shared, size_t leg) : shared_(std::move(shared)),leg_(leg) {}
  bool exchange(unsigned joint,const VirtualMotorCommand& cmd,RotorSample& sample) override {
    if(joint>=3) return false;
    const size_t i=3*leg_+joint;
    std::lock_guard<std::mutex> lock(shared_->mutex);
    if (!shared_->stateValid || Clock::now()-shared_->stateAt>std::chrono::milliseconds(100)) return false;
    sample={shared_->q[i],shared_->dq[i],0.};
    shared_->virtualBrake[i]=cmd.brake;
    shared_->virtualTorque[i]=cmd.brake ? 0. : cmd.rotorTorque;
    return true;
  }
 private:
  std::shared_ptr<Shared> shared_;
  size_t leg_;
};
} // namespace

int main(int argc,char** argv) {
  ros::init(argc,argv,"colt_shadow_runtime");
  ros::NodeHandle nh;
  auto shared=std::make_shared<Shared>();
  Input input(shared);
  ros::AsyncSpinner spinner(2); spinner.start();
  const auto deadline=Clock::now()+std::chrono::seconds(5);
  while (ros::ok() && Clock::now()<deadline) {
    bool ready;
    {std::lock_guard<std::mutex> lock(shared->mutex); ready=shared->stateValid && shared->commandValid;}
    if (ready) break;
    ros::WallDuration(0.01).sleep();
  }
  try {
    {
      std::lock_guard<std::mutex> lock(shared->mutex);
      if(!shared->stateValid || !shared->commandValid) throw std::runtime_error("missing preview or shadow command");
    }
    // Mock-only assumptions: preview coordinates are treated as virtual rotor
    // coordinates (ratio=1). These are not validated real joint limits.
    FourLegRuntime::Config config{{
      {JointMapping(0,0,1,1),{-3.14,3.14,0.01,0.01,20}},{JointMapping(0,0,1,1),{-3.14,3.14,0.01,0.01,20}},{JointMapping(0,0,1,1),{-2.72,0,0.01,0.01,20}},
      {JointMapping(0,0,1,1),{-3.14,3.14,0.01,0.01,20}},{JointMapping(0,0,1,1),{-3.14,3.14,0.01,0.01,20}},{JointMapping(0,0,1,1),{-2.72,0,0.01,0.01,20}},
      {JointMapping(0,0,1,1),{-3.14,3.14,0.01,0.01,20}},{JointMapping(0,0,1,1),{-3.14,3.14,0.01,0.01,20}},{JointMapping(0,0,1,1),{-2.72,0,0.01,0.01,20}},
      {JointMapping(0,0,1,1),{-3.14,3.14,0.01,0.01,20}},{JointMapping(0,0,1,1),{-3.14,3.14,0.01,0.01,20}},{JointMapping(0,0,1,1),{-2.72,0,0.01,0.01,20}}
    }};
    FourLegRuntime::BusArray buses;
    for(size_t i=0;i<4;++i) buses[i].reset(new SimBus(shared,i));
    FourLegRuntime::EnableMask enabled; enabled.fill(true);
    FourLegRuntime runtime(config,std::move(buses),std::chrono::microseconds(1900),std::chrono::milliseconds(100),enabled);
    auto publisher=nh.advertise<sensor_msgs::JointState>("/colt/runtime_shadow_command",1);
    runtime.start();
    ROS_WARN("SIMULATED FOUR-LEG RUNTIME: no serial port or physical motor output; limits are mock assumptions.");
    std::uint64_t sequence=0;
    bool armedOnce=false;
    ros::WallRate loop(500);
    auto lastPublish=Clock::now();
    while(ros::ok() && !runtime.faulted()) {
      std::array<double,12> q,effort;
      std::uint64_t current;
      {
        std::lock_guard<std::mutex> lock(shared->mutex);
        if(!shared->stateValid || !shared->commandValid || Clock::now()-shared->stateAt>std::chrono::milliseconds(100) ||
           Clock::now()-shared->commandAt>std::chrono::milliseconds(100)) throw std::runtime_error("shadow source stale");
        q=shared->q; effort=shared->effort; current=shared->commandSequence;
      }
      if(current!=sequence) {
        FourLegRuntime::Commands commands;
        for(size_t i=0;i<12;++i) {
          const auto& limits=config[i].limits;
          commands[i]={std::max(limits.lower,std::min(limits.upper,q[i])),0,0,0,effort[i]};
        }
        runtime.setCommands(commands); sequence=current;
      }
      if(!armedOnce && runtime.feedbackFresh()) armedOnce=runtime.armForSimulation(true);
      const auto now=Clock::now();
      if(now-lastPublish>=std::chrono::milliseconds(50)) {
        sensor_msgs::JointState msg; msg.header.stamp=ros::Time::now();
        {std::lock_guard<std::mutex> lock(shared->mutex);
          for(size_t i=0;i<12;++i) { msg.name.push_back(names[i]); msg.effort.push_back(shared->virtualTorque[i]); }
        }
        publisher.publish(msg); lastPublish=now;
      }
      loop.sleep();
    }
    const bool fault=runtime.faulted(); runtime.stop();
    if(fault) throw std::runtime_error("simulated runtime fault latched");
  } catch(const std::exception& e) { ROS_ERROR_STREAM("Shadow runtime stopped: " << e.what()); return 1; }
  return 0;
}
