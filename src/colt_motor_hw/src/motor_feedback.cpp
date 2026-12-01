#include <colt_motor_hw/Bus.h>
#include <ros/ros.h>
#include <sensor_msgs/JointState.h>
#include <array>
#include <atomic>
#include <mutex>
#include <thread>

// State values and units are SDK rotor-side values, not URDF joint values.
struct Motor { const char* name; int id; };
struct Leg { const char* port; std::array<Motor,3> motors; };
const std::array<Leg,4> legs{{
  {"/dev/serial/by-id/usb-FTDI_USB__-__Serial_Converter_FTBNSBNW-if00-port0", {{{"LF_HAA",2},{"LF_HFE",0},{"LF_KFE",1}}}},
  {"/dev/serial/by-id/usb-FTDI_USB__-__Serial_Converter_FTBNSBNW-if01-port0", {{{"LH_HAA",5},{"LH_HFE",3},{"LH_KFE",4}}}},
  {"/dev/serial/by-id/usb-FTDI_USB__-__Serial_Converter_FTBNSBNW-if02-port0", {{{"RF_HAA",8},{"RF_HFE",6},{"RF_KFE",7}}}},
  {"/dev/serial/by-id/usb-FTDI_USB__-__Serial_Converter_FTBNSBNW-if03-port0", {{{"RH_HAA",11},{"RH_HFE",9},{"RH_KFE",10}}}}
}};
struct Sample { double q=0, dq=0, tau=0; Clock::time_point stamp{}; };

int main(int argc,char** argv) {
  ros::init(argc,argv,"colt_motor_feedback");
  ros::NodeHandle nh;
  ros::Publisher publisher=nh.advertise<sensor_msgs::JointState>("/colt/motor_rotor_states",1);
  std::array<Sample,12> samples{};
  std::array<std::thread,4> threads;
  std::mutex mutex;
  std::atomic<bool> stop{false}, failed{false};
  for (size_t i=0;i<4;++i) threads[i]=std::thread([&,i] {
    try {
      Bus bus(legs[i].port);
      const auto type=MotorType::GO_M8010_6;
      const auto brake=queryMotorMode(type,MotorMode::BRAKE);
      auto next=Clock::now();
      while (!stop.load() && ros::ok()) {
        for (size_t j=0;j<3 && !stop.load();++j) {
          MotorCmd cmd{}; MotorData data{};
          cmd.motorType=data.motorType=type;
          cmd.id=legs[i].motors[j].id; cmd.mode=brake;
          // SDK MotorCmd has an empty user-provided constructor: initialize
          // every encoded control field even though BRAKE ignores them.
          cmd.tau=cmd.q=cmd.dq=cmd.kp=cmd.kd=0.f;
          if (!bus.exchange(cmd,data)) throw std::runtime_error(std::string("invalid BRAKE feedback from ")+legs[i].motors[j].name);
          std::lock_guard<std::mutex> lock(mutex);
          samples[3*i+j]={data.q,data.dq,data.tau,Clock::now()};
        }
        next+=std::chrono::microseconds(1900);
        if (Clock::now()>next) next=Clock::now();
        std::this_thread::sleep_until(next);
      }
    } catch (const std::exception& e) {
      ROS_ERROR_STREAM("Motor feedback bus " << i << ": " << e.what());
      failed.store(true); stop.store(true);
    }
  });
  ROS_WARN("BRAKE commands are sent continuously; /colt/motor_rotor_states contains rotor-side values, not joint states.");
  ros::WallRate rate(100);
  const auto startupDeadline=Clock::now()+std::chrono::seconds(5);
  while (ros::ok() && !stop.load()) {
    sensor_msgs::JointState message;
    bool complete=true, stale=false;
    const auto now=Clock::now();
    {
      std::lock_guard<std::mutex> lock(mutex);
      for (size_t i=0;i<4;++i) for (size_t j=0;j<3;++j) {
        const auto& sample=samples[3*i+j];
        if (sample.stamp==Clock::time_point{}) complete=false;
        else if (now-sample.stamp>std::chrono::milliseconds(100)) stale=true;
        message.name.push_back(legs[i].motors[j].name);
        message.position.push_back(sample.q);
        message.velocity.push_back(sample.dq);
        message.effort.push_back(sample.tau);
      }
    }
    if (stale || (!complete && now>startupDeadline)) {
      ROS_ERROR("Motor feedback stale or incomplete; stopping all bus workers.");
      failed.store(true); stop.store(true); break;
    }
    if (complete) { message.header.stamp=ros::Time::now(); publisher.publish(message); }
    ros::spinOnce();
    rate.sleep();
  }
  stop.store(true);
  for (auto& thread:threads) thread.join();
  return failed.load() ? 1 : 0;
}
