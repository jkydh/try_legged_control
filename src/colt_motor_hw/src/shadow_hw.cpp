#include <controller_manager/controller_manager.h>
#include <hardware_interface/imu_sensor_interface.h>
#include <hardware_interface/joint_state_interface.h>
#include <hardware_interface/robot_hw.h>
#include <legged_common/hardware_interface/ContactSensorInterface.h>
#include <legged_common/hardware_interface/HybridJointInterface.h>
#include <colt_motor_hw/ShadowTorqueLimit.h>
#include <ros/ros.h>
#include <sensor_msgs/Imu.h>
#include <sensor_msgs/JointState.h>
#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <map>
#include <mutex>
#include <string>

namespace {
using Clock=std::chrono::steady_clock;
const std::array<std::string,12> names{{"LF_HAA","LF_HFE","LF_KFE","LH_HAA","LH_HFE","LH_KFE",
                                       "RF_HAA","RF_HFE","RF_KFE","RH_HAA","RH_HFE","RH_KFE"}};
struct Joint { double q=0,dq=0,tau=0,qDes=0,dqDes=0,kp=0,kd=0,ff=0; };

class ShadowHW : public hardware_interface::RobotHW {
 public:
  ShadowHW(ros::NodeHandle& nh, ros::NodeHandle& privateNh) : nh_(nh) {
    privateNh.param("allow_shadow_controllers",allowControllers_,false);
    for (size_t i=0;i<names.size();++i) {
      privateNh.param("output_torque_limit_nm/"+names[i], torqueLimits_[i], 20.0);
      if (!std::isfinite(torqueLimits_[i]) || torqueLimits_[i]<=0 || torqueLimits_[i]>20.0)
        throw std::invalid_argument("Shadow output torque limits must be finite, positive and no greater than 20 Nm");
      auto& j=joints_[i];
      hardware_interface::JointStateHandle state(names[i],&j.q,&j.dq,&j.tau);
      jointStates_.registerHandle(state);
      hybrid_.registerHandle(legged::HybridJointHandle(state,&j.qDes,&j.dqDes,&j.kp,&j.kd,&j.ff));
    }
    imu_.registerHandle(hardware_interface::ImuSensorHandle("base_imu","base_imu",orientation_.data(),
        orientationCov_.data(),angular_.data(),angularCov_.data(),acceleration_.data(),accelerationCov_.data()));
    const std::array<std::string,4> feet{{"LF_FOOT","RF_FOOT","LH_FOOT","RH_FOOT"}};
    for (size_t i=0;i<feet.size();++i) contacts_.registerHandle(legged::ContactSensorHandle(feet[i],&contact_[i]));
    registerInterface(&jointStates_); registerInterface(&hybrid_); registerInterface(&imu_); registerInterface(&contacts_);
    stateSubscriber_=nh_.subscribe("/colt/joint_states_preview",1,&ShadowHW::stateCallback,this,ros::TransportHints().tcpNoDelay());
    imuSubscriber_=nh_.subscribe("/h30/imu",1,&ShadowHW::imuCallback,this,ros::TransportHints().tcpNoDelay());
    output_=nh_.advertise<sensor_msgs::JointState>("/colt/shadow_command",1);
    limitedOutput_=nh_.advertise<sensor_msgs::JointState>("/colt/shadow_limited_command",1);
    ROS_WARN("SHADOW ONLY: no command transport, no motor actuation, and all contact flags false/unknown.");
  }
  bool prepareSwitch(const std::list<hardware_interface::ControllerInfo>& start,
                     const std::list<hardware_interface::ControllerInfo>&) override {
    if (!allowControllers_ && !start.empty()) {
      ROS_ERROR("Controller start blocked: allow_shadow_controllers is false."); return false;
    }
    return true;
  }
  bool read() {
    std::lock_guard<std::mutex> lock(mutex_);
    const auto now=Clock::now();
    if (!haveState_ || !haveImu_ || now-stateAt_>std::chrono::milliseconds(100) || now-imuAt_>std::chrono::milliseconds(100)) return false;
    for (size_t i=0;i<names.size();++i) { joints_[i].q=state_.position[i]; joints_[i].dq=state_.velocity[i]; joints_[i].tau=state_.effort[i]; }
    orientation_={{imuMsg_.orientation.x,imuMsg_.orientation.y,imuMsg_.orientation.z,imuMsg_.orientation.w}};
    angular_={{imuMsg_.angular_velocity.x,imuMsg_.angular_velocity.y,imuMsg_.angular_velocity.z}};
    acceleration_={{imuMsg_.linear_acceleration.x,imuMsg_.linear_acceleration.y,imuMsg_.linear_acceleration.z}};
    for(size_t i=0;i<9;++i) { orientationCov_[i]=imuMsg_.orientation_covariance[i]; angularCov_[i]=imuMsg_.angular_velocity_covariance[i]; accelerationCov_[i]=imuMsg_.linear_acceleration_covariance[i]; }
    return true;
  }
  bool publishShadow() {
    if (Clock::now()-lastPublish_<std::chrono::milliseconds(50)) return true;
    lastPublish_=Clock::now();
    sensor_msgs::JointState msg; msg.header.stamp=ros::Time::now();
    sensor_msgs::JointState limited; limited.header=msg.header;
    for (size_t i=0;i<names.size();++i) {
      const auto& j=joints_[i];
      const double requested=j.kp*(j.qDes-j.q)+j.kd*(j.dqDes-j.dq)+j.ff;
      if (!std::isfinite(requested) || !std::isfinite(j.qDes) || !std::isfinite(j.dqDes)) return false;
      msg.name.push_back(names[i]); msg.position.push_back(j.qDes); msg.velocity.push_back(j.dqDes); msg.effort.push_back(requested);
      limited.name.push_back(names[i]); limited.position.push_back(j.qDes); limited.velocity.push_back(j.dqDes);
      limited.effort.push_back(colt_motor_hw::limitShadowTorque(requested,torqueLimits_[i]));
    }
    output_.publish(msg);
    limitedOutput_.publish(limited);
    return true;
  }
 private:
  void stateCallback(const sensor_msgs::JointState::ConstPtr& msg) {
    if (msg->header.stamp.isZero() || std::abs((ros::Time::now()-msg->header.stamp).toSec())>0.1 || msg->name.size()!=12 ||
        msg->position.size()!=12 || msg->velocity.size()!=12 || msg->effort.size()!=12) return;
    std::map<std::string,size_t> byName;
    for(size_t i=0;i<12;++i) if(!byName.emplace(msg->name[i],i).second) return;
    sensor_msgs::JointState ordered; ordered.header=msg->header;
    for(const auto& name:names) {
      const auto it=byName.find(name); if(it==byName.end()) return;
      const auto i=it->second;
      if(!std::isfinite(msg->position[i]) || !std::isfinite(msg->velocity[i]) || !std::isfinite(msg->effort[i])) return;
      ordered.position.push_back(msg->position[i]); ordered.velocity.push_back(msg->velocity[i]); ordered.effort.push_back(msg->effort[i]);
    }
    std::lock_guard<std::mutex> lock(mutex_); state_=std::move(ordered); stateAt_=Clock::now(); haveState_=true;
  }
  void imuCallback(const sensor_msgs::Imu::ConstPtr& msg) {
    if(msg->header.frame_id!="base_imu" || msg->header.stamp.isZero() || std::abs((ros::Time::now()-msg->header.stamp).toSec())>0.1 ||
       msg->orientation_covariance[0]<0) return;
    const std::array<double,10> values{{msg->orientation.x,msg->orientation.y,msg->orientation.z,msg->orientation.w,
        msg->angular_velocity.x,msg->angular_velocity.y,msg->angular_velocity.z,
        msg->linear_acceleration.x,msg->linear_acceleration.y,msg->linear_acceleration.z}};
    for (double value:values) if(!std::isfinite(value)) return;
    double norm=0; for(size_t i=0;i<4;++i) norm+=values[i]*values[i];
    if(norm<0.81 || norm>1.21) return;
    for (size_t i=0;i<9;++i) if(!std::isfinite(msg->orientation_covariance[i]) || !std::isfinite(msg->angular_velocity_covariance[i]) ||
                                 !std::isfinite(msg->linear_acceleration_covariance[i])) return;
    std::lock_guard<std::mutex> lock(mutex_); imuMsg_=*msg; imuAt_=Clock::now(); haveImu_=true;
  }
  ros::NodeHandle nh_;
  ros::Subscriber stateSubscriber_,imuSubscriber_;
  ros::Publisher output_,limitedOutput_;
  hardware_interface::JointStateInterface jointStates_;
  legged::HybridJointInterface hybrid_;
  hardware_interface::ImuSensorInterface imu_;
  legged::ContactSensorInterface contacts_;
  std::array<Joint,12> joints_{};
  std::array<double,12> torqueLimits_{};
  std::array<bool,4> contact_{{false,false,false,false}};
  std::array<double,4> orientation_{{0,0,0,1}};
  std::array<double,3> angular_{},acceleration_{};
  std::array<double,9> orientationCov_{},angularCov_{},accelerationCov_{};
  std::mutex mutex_;
  sensor_msgs::JointState state_;
  sensor_msgs::Imu imuMsg_;
  Clock::time_point stateAt_{},imuAt_{},lastPublish_{};
  bool haveState_=false,haveImu_=false,allowControllers_=false;
};
}

int main(int argc,char** argv) {
  ros::init(argc,argv,"colt_shadow_hw");
  ros::NodeHandle nh,privateNh("~");
  ShadowHW hw(nh,privateNh);
  controller_manager::ControllerManager manager(&hw,nh);
  ros::AsyncSpinner spinner(2); spinner.start();
  const auto deadline=Clock::now()+std::chrono::seconds(5);
  while(ros::ok() && !hw.read() && Clock::now()<deadline) ros::WallDuration(0.01).sleep();
  if(!ros::ok() || !hw.read()) { ROS_FATAL("Shadow hardware lacks fresh joint preview or IMU."); return 1; }
  ros::WallRate rate(500);
  auto last=Clock::now();
  while(ros::ok()) {
    const auto now=Clock::now(); const auto seconds=std::chrono::duration<double>(now-last).count(); last=now;
    if(seconds<=0 || !hw.read()) { ROS_FATAL("Shadow inputs stale or invalid; exiting."); return 1; }
    manager.update(ros::Time::now(),ros::Duration(seconds));
    if(!hw.publishShadow()) { ROS_FATAL("Non-finite shadow command; exiting."); return 1; }
    rate.sleep();
  }
  return 0;
}
