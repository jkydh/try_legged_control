#include <colt_motor_hw/Bus.h>
#include <colt_motor_hw/FeedbackTiming.h>
#include <diagnostic_msgs/DiagnosticArray.h>
#include <diagnostic_msgs/DiagnosticStatus.h>
#include <diagnostic_msgs/KeyValue.h>
#include <ros/ros.h>
#include <sensor_msgs/JointState.h>
#include <algorithm>
#include <array>
#include <atomic>
#include <cmath>
#include <mutex>
#include <set>
#include <thread>
#include <vector>

// State values and units are SDK rotor-side values, not URDF joint values.
struct Motor { const char* name; int id; };
struct Leg { const char* port; std::array<Motor,3> motors; };
const std::array<Leg,4> legs{{
  {"/dev/serial/by-id/usb-FTDI_USB__-__Serial_Converter_FTBNSBNW-if00-port0", {{{"LF_HAA",2},{"LF_HFE",0},{"LF_KFE",1}}}},
  {"/dev/serial/by-id/usb-FTDI_USB__-__Serial_Converter_FTBNSBNW-if01-port0", {{{"LH_HAA",5},{"LH_HFE",3},{"LH_KFE",4}}}},
  {"/dev/serial/by-id/usb-FTDI_USB__-__Serial_Converter_FTBNSBNW-if02-port0", {{{"RF_HAA",8},{"RF_HFE",6},{"RF_KFE",7}}}},
  {"/dev/serial/by-id/usb-FTDI_USB__-__Serial_Converter_FTBNSBNW-if03-port0", {{{"RH_HAA",11},{"RH_HFE",9},{"RH_KFE",10}}}}
}};
struct Sample { double q=0, dq=0, tau=0; Clock::time_point stamp{}; std::uint64_t sequence=0; };

int main(int argc,char** argv) {
  ros::init(argc,argv,"colt_motor_feedback");
  ros::NodeHandle nh;
  ros::NodeHandle privateNh("~");
  double publishHz=100.; bool timingEnabled=false;
  privateNh.param("publish_rate_hz",publishHz,100.);
  privateNh.param("enable_timing_diagnostics",timingEnabled,false);
  std::vector<std::string> ports;
  if (!privateNh.getParam("ports", ports))
    for (const auto& leg : legs) ports.emplace_back(leg.port);
  if (ports.size()!=4 || std::set<std::string>(ports.begin(),ports.end()).size()!=4 ||
      std::any_of(ports.begin(),ports.end(),[](const std::string& port){ return port.empty(); })) {
    ROS_FATAL("Expected four distinct serial ports in LF,LH,RF,RH order"); return 1;
  }
  if(!std::isfinite(publishHz) || publishHz<10. || publishHz>600.) {
    ROS_FATAL("publish_rate_hz must be between 10 and 600 Hz"); return 1;
  }
  ros::Publisher publisher=nh.advertise<sensor_msgs::JointState>("/colt/motor_rotor_states",1);
  ros::Publisher timingPublisher;
  if(timingEnabled) timingPublisher=nh.advertise<diagnostic_msgs::DiagnosticArray>("/colt/motor_feedback_timing",1);
  std::array<Sample,12> samples{};
  std::array<std::thread,4> threads;
  std::mutex mutex;
  std::atomic<bool> stop{false}, failed{false};
  for (size_t i=0;i<4;++i) threads[i]=std::thread([&,i] {
    try {
      Bus bus(ports[i].c_str());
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
          const auto received=Clock::now();
          std::lock_guard<std::mutex> lock(mutex);
          auto& sample=samples[3*i+j];
          sample.q=data.q; sample.dq=data.dq; sample.tau=data.tau; sample.stamp=received; ++sample.sequence;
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
  ROS_INFO_STREAM("Rotor state publication target=" << publishHz << " Hz; this does not guarantee new feedback for every motor.");
  ros::WallRate rate(publishHz);
  colt_motor_hw::FeedbackTiming timing;
  Clock::time_point nextTiming{};
  const auto startupDeadline=Clock::now()+std::chrono::seconds(5);
  while (ros::ok() && !stop.load()) {
    sensor_msgs::JointState message;
    bool complete=true, stale=false;
    std::array<Sample,12> snapshot;
    {
      std::lock_guard<std::mutex> lock(mutex);
      snapshot=samples;
    }
    const auto now=Clock::now();
    for (size_t i=0;i<4;++i) for (size_t j=0;j<3;++j) {
        const auto& sample=snapshot[3*i+j];
        if (sample.stamp==Clock::time_point{}) complete=false;
        else if (now-sample.stamp>std::chrono::milliseconds(100)) stale=true;
        message.name.push_back(legs[i].motors[j].name);
        message.position.push_back(sample.q);
        message.velocity.push_back(sample.dq);
        message.effort.push_back(sample.tau);
    }
    if (stale || (!complete && now>startupDeadline)) {
      ROS_ERROR("Motor feedback stale or incomplete; stopping all bus workers.");
      failed.store(true); stop.store(true); break;
    }
    if (complete) {
      message.header.stamp=ros::Time::now(); publisher.publish(message);
      if(timingEnabled) {
        std::array<colt_motor_hw::FeedbackTiming::Sample,12> times;
        for(size_t i=0;i<12;++i) times[i]={snapshot[i].stamp,snapshot[i].sequence};
        timing.observe(now,times);
        if(nextTiming==Clock::time_point{}) nextTiming=now+std::chrono::seconds(5);
        if(now>=nextTiming) {
          const auto report=timing.take(now);
          diagnostic_msgs::DiagnosticArray output; output.header.stamp=message.header.stamp;
          auto value=[](const std::string& key,const std::string& v) { diagnostic_msgs::KeyValue kv; kv.key=key; kv.value=v; return kv; };
          diagnostic_msgs::DiagnosticStatus summary;
          summary.name="colt/motor_feedback_timing"; summary.hardware_id="host_receive_time";
          summary.level=diagnostic_msgs::DiagnosticStatus::WARN;
          summary.message="BRAKE-only timing; timestamps are host receive times, not motor sample times";
          summary.values.push_back(value("window_s",std::to_string(report.duration)));
          summary.values.push_back(value("publish_hz",std::to_string(report.published/report.duration)));
          summary.values.push_back(value("all_12_fresh_publish_hz",std::to_string(report.allFresh/report.duration)));
          summary.values.push_back(value("max_receive_skew_ms",std::to_string(report.maxSkewMs)));
          output.status.push_back(summary);
          for(size_t i=0;i<12;++i) {
            const auto& s=report.motors[i]; diagnostic_msgs::DiagnosticStatus motor;
            motor.name=std::string("colt/motor_feedback_timing/")+legs[i/3].motors[i%3].name;
            motor.hardware_id="host_receive_time"; motor.level=diagnostic_msgs::DiagnosticStatus::WARN;
            motor.message="rate and age are diagnostics, not a real-time guarantee";
            motor.values.push_back(value("received_hz",std::to_string(s.received/report.duration)));
            motor.values.push_back(value("fresh_publish_hz",std::to_string(s.fresh/report.duration)));
            motor.values.push_back(value("duplicate_publications",std::to_string(s.duplicates)));
            motor.values.push_back(value("skipped_received_samples",std::to_string(s.skipped)));
            motor.values.push_back(value("max_receive_age_ms",std::to_string(s.maxAgeMs)));
            output.status.push_back(motor);
          }
          timingPublisher.publish(output);
          nextTiming=now+std::chrono::seconds(5);
        }
      }
    }
    ros::spinOnce();
    rate.sleep();
  }
  stop.store(true);
  for (auto& thread:threads) thread.join();
  return failed.load() ? 1 : 0;
}
