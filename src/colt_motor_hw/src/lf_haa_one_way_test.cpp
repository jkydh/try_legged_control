#include <colt_motor_hw/BrakeOnlyRuntimeBus.h>
#include <colt_motor_hw/TorqueRuntimeBus.h>
#include <ros/ros.h>
#include <sensor_msgs/JointState.h>
#include <array>
#include <chrono>
#include <cmath>
#include <memory>
#include <stdexcept>
#include <string>

// Single-joint bring-up only, NOT MPC. This executable can move ID 2.
// A physical power-cut emergency stop is mandatory; software BRAKE is best effort.
int main(int argc,char** argv) {
  ros::init(argc,argv,"colt_lf_haa_one_way_test");
  if(argc!=2 || std::string(argv[1])!="--confirm-lf-haa-ccw-5deg-estop") {
    ROS_ERROR("Requires --confirm-lf-haa-ccw-5deg-estop after verifying safe travel and independent power cutoff");
    return 2;
  }
  using namespace colt_motor_hw;
  using Clock=FourLegRuntime::Clock;
  const std::array<std::string,4> ports{{
      "/dev/serial/by-id/usb-FTDI_USB__-__Serial_Converter_FTBNSBNW-if00-port0",
      "/dev/serial/by-id/usb-FTDI_USB__-__Serial_Converter_FTBNSBNW-if01-port0",
      "/dev/serial/by-id/usb-FTDI_USB__-__Serial_Converter_FTBNSBNW-if02-port0",
      "/dev/serial/by-id/usb-FTDI_USB__-__Serial_Converter_FTBNSBNW-if03-port0"}};
  const std::array<std::array<int,3>,4> ids{{{{2,0,1}},{{5,3,4}},{{8,6,7}},{{11,9,10}}}};
  constexpr double pi=3.14159265358979323846;
  constexpr double angle=5.*pi/180.;
  constexpr double duration=10.;
  constexpr double testTorqueLimit=2.;
  try {
    const double ratio=queryGearRatio(MotorType::GO_M8010_6);
    if(!std::isfinite(ratio) || ratio<6.0 || ratio>6.7) throw std::runtime_error("unexpected SDK gear ratio");
    RotorSample initial{};
    {
      BrakeOnlyRuntimeBus probe(ports[0].c_str(),ids[0]);
      if(!probe.exchange(0,{true,0.},initial)) throw std::runtime_error("LF_HAA initial BRAKE feedback failed");
    }
    if(!std::isfinite(initial.q) || !std::isfinite(initial.dq) || std::abs(initial.dq/ratio)>0.4)
      throw std::runtime_error("LF_HAA initial feedback invalid or moving");
    // LF_HAA raw rotor q was physically verified to increase CCW. Absolute q
    // is used only for this process; this does not overwrite calibration.
    const double start=initial.q/ratio;
    RuntimeJointConfig neutral{JointMapping(0,0,1,ratio),{-10000,10000,0.01,0.01,testTorqueLimit},false};
    FourLegRuntime::Config config{{neutral,neutral,neutral,neutral,neutral,neutral,neutral,neutral,neutral,neutral,neutral,neutral}};
    config[0]={JointMapping(0,0,1,ratio),{start-0.01,start+angle,0.01,0.002,testTorqueLimit},true};
    FourLegRuntime::BusArray buses;
    for(size_t i=0;i<4;++i) buses[i].reset(new TorqueRuntimeBus(
        std::unique_ptr<SdkTransport>(new SdkSerialTransport(ports[i].c_str())),ids[i],ratio,testTorqueLimit));
    FourLegRuntime::EnableMask mask{}; mask[0]=true;
    FourLegRuntime runtime(config,std::move(buses),std::chrono::microseconds(1900),std::chrono::milliseconds(50),mask);
    ros::NodeHandle nh;
    auto publisher=nh.advertise<sensor_msgs::JointState>("/colt/lf_haa_one_way_test",1);
    runtime.start();
    const auto deadline=Clock::now()+std::chrono::seconds(5);
    while(ros::ok() && !runtime.feedbackFresh() && !runtime.faulted() && Clock::now()<deadline)
      ros::WallDuration(0.005).sleep();
    if(!ros::ok() || runtime.faulted() || !runtime.feedbackFresh()) throw std::runtime_error("initial 12-motor feedback failed");
    auto samples=runtime.snapshot();
    if(std::abs(samples[0].state.q-start)>0.01 || std::abs(samples[0].state.dq)>0.4)
      throw std::runtime_error("LF_HAA moved during startup; no FOC command sent");
    FourLegRuntime::Commands commands{};
    for(auto& cmd:commands) cmd={0,0,0,0,0};
    commands[0]={start,0,20.,0.15,0};
    runtime.setCommands(commands);
    if(!runtime.armForConfirmedSingleJointTest(true)) throw std::runtime_error("single-joint arming rejected");
    ROS_WARN("ONE-JOINT MOTION: LF_HAA CCW target 5 deg, output command limit 2 Nm, other motors BRAKE; independent power cutoff required.");
    const auto begin=Clock::now();
    auto lastReport=begin;
    ros::WallRate rate(500);
    bool fault=false;
    while(ros::ok() && !runtime.faulted()) {
      const auto now=Clock::now();
      const double elapsed=std::chrono::duration<double>(now-begin).count();
      samples=runtime.snapshot();
      const auto& joint=samples[0];
      const double relative=joint.state.q-start;
      if(!runtime.feedbackFresh() || !std::isfinite(relative) || std::abs(joint.state.dq)>1.0 ||
         std::abs(joint.torque)>3.0 || relative < -0.01 || relative > angle+0.005) {
        ROS_ERROR_STREAM("Stopping on feedback/speed/estimated-torque/position limit: q_deg=" << relative*180/pi
                         << " dq=" << joint.state.dq << " estimated_joint_torque=" << joint.torque);
        fault=true; break;
      }
      const double s=std::min(1.,std::max(0.,elapsed/duration));
      const double blend=s*s*(3-2*s), blendRate=6*s*(1-s)/duration;
      commands[0]={start+angle*blend,angle*blendRate,20.,0.15,0};
      runtime.setCommands(commands);
      if(now-lastReport>=std::chrono::milliseconds(500)) {
        sensor_msgs::JointState msg; msg.header.stamp=ros::Time::now(); msg.name={"LF_HAA"};
        msg.position={relative}; msg.velocity={joint.state.dq}; msg.effort={joint.torque}; publisher.publish(msg);
        ROS_INFO_STREAM("desired_ccw_deg=" << angle*blend*180/pi << " actual_ccw_deg=" << relative*180/pi
                        << " joint_velocity=" << joint.state.dq << " estimated_joint_torque=" << joint.torque);
        lastReport=now;
      }
      if(elapsed>=duration+2.) break;
      rate.sleep();
    }
    fault=fault || runtime.faulted();
    const auto final=runtime.snapshot();
    runtime.stop();
    const auto ack=runtime.stopAcknowledgements();
    bool allAck=true;
    std::string ackText;
    for (const bool value:ack) { allAck=allAck && value; ackText += value ? '1' : '0'; }
    ROS_WARN_STREAM("BRAKE attempted on all motors; final_ccw_deg=" << (final[0].state.q-start)*180/pi
                    << " brake_ack=" << ackText << "; power cutoff is independent.");
    if(fault || !ros::ok() || !allAck) return 1;
    if(std::abs((final[0].state.q-start)-angle)>pi/180.) {
      ROS_WARN("Target not within one degree; inspect motion and loading before retrying."); return 1;
    }
    return 0;
  } catch(const std::exception& error) { ROS_FATAL_STREAM("Single-joint test stopped: " << error.what()); return 1; }
}
