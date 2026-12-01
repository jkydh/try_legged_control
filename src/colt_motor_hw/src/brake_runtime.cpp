#include <colt_motor_hw/BrakeOnlyRuntimeBus.h>
#include <ros/ros.h>
#include <sensor_msgs/JointState.h>
#include <array>
#include <chrono>
#include <memory>
#include <string>

// Experimental diagnostic only. Owns all four ports; cannot issue FOC.
// Never run with colt_motor_feedback or any other serial-port owner.
int main(int argc, char** argv) {
  ros::init(argc, argv, "colt_brake_runtime");
  ros::NodeHandle nh;
  using namespace colt_motor_hw;
  const std::array<std::string,12> names{{"LF_HAA","LF_HFE","LF_KFE","LH_HAA","LH_HFE","LH_KFE",
                                          "RF_HAA","RF_HFE","RF_KFE","RH_HAA","RH_HFE","RH_KFE"}};
  const std::array<std::string,4> ports{{
      "/dev/serial/by-id/usb-FTDI_USB__-__Serial_Converter_FTBNSBNW-if00-port0",
      "/dev/serial/by-id/usb-FTDI_USB__-__Serial_Converter_FTBNSBNW-if01-port0",
      "/dev/serial/by-id/usb-FTDI_USB__-__Serial_Converter_FTBNSBNW-if02-port0",
      "/dev/serial/by-id/usb-FTDI_USB__-__Serial_Converter_FTBNSBNW-if03-port0"}};
  const std::array<std::array<int,3>,4> ids{{{{2,0,1}},{{5,3,4}},{{8,6,7}},{{11,9,10}}}};
  try {
    FourLegRuntime::BusArray buses;
    for (size_t i=0;i<4;++i) buses[i].reset(new BrakeOnlyRuntimeBus(ports[i].c_str(), ids[i]));
    // Identity mapping preserves SDK rotor units in this diagnostic. It is not
    // calibrated joint state. Limits are never used because this node cannot arm.
    RuntimeJointConfig identity{JointMapping(0,0,1,1), JointLimits{-1,1,0,0,20}};
    FourLegRuntime::Config config{{identity,identity,identity,identity,identity,identity,
                                   identity,identity,identity,identity,identity,identity}};
    FourLegRuntime runtime(config,std::move(buses),std::chrono::microseconds(1900),std::chrono::milliseconds(100));
    auto publisher=nh.advertise<sensor_msgs::JointState>("/colt/brake_runtime_rotor_states",1);
    runtime.start();
    ROS_WARN("BRAKE-ONLY DIAGNOSTIC: owns all four serial buses; no FOC commands are supported.");
    ros::WallRate rate(100);
    const auto start=FourLegRuntime::Clock::now();
    const auto deadline=start+std::chrono::seconds(5);
    auto lastReport=start;
    bool receivedAll=false;
    while (ros::ok() && !runtime.faulted()) {
      if (!runtime.feedbackFresh()) {
        if (receivedAll || FourLegRuntime::Clock::now()>deadline) throw std::runtime_error("missing or stale motor feedback");
      } else {
        receivedAll=true;
        const auto samples=runtime.snapshot();
        sensor_msgs::JointState msg;
        msg.header.stamp=ros::Time::now();
        for(size_t i=0;i<12;++i) {
          msg.name.push_back(names[i]);
          msg.position.push_back(samples[i].state.q);
          msg.velocity.push_back(samples[i].state.dq);
          msg.effort.push_back(samples[i].torque);
        }
        publisher.publish(msg);
      }
      const auto now=FourLegRuntime::Clock::now();
      if (now-lastReport>=std::chrono::seconds(5)) {
        const auto counts=runtime.exchanges();
        const double seconds=std::chrono::duration<double>(now-start).count();
        for (size_t i=0;i<4;++i) {
          ROS_INFO_STREAM("BRAKE valid_hz " << names[3*i] << '=' << counts[3*i]/seconds << ' '
                          << names[3*i+1] << '=' << counts[3*i+1]/seconds << ' '
                          << names[3*i+2] << '=' << counts[3*i+2]/seconds);
        }
        lastReport=now;
      }
      rate.sleep();
    }
    const bool fault=runtime.faulted();
    runtime.stop();
    if (fault) throw std::runtime_error("motor communication failure");
  } catch(const std::exception& e) {
    ROS_FATAL_STREAM("BRAKE diagnostic stopped: " << e.what());
    return 1;
  }
  return 0;
}
