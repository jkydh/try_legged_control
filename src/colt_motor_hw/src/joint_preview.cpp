#include <colt_motor_hw/JointMapping.h>
#include <boost/property_tree/json_parser.hpp>
#include <ros/ros.h>
#include <sensor_msgs/JointState.h>
#include <array>
#include <cmath>
#include <map>
#include <memory>
#include <set>
#include <string>

namespace {
const std::array<std::string,12> names{{"LF_HAA","LF_HFE","LF_KFE","LH_HAA","LH_HFE","LH_KFE",
                                       "RF_HAA","RF_HFE","RF_KFE","RH_HAA","RH_HFE","RH_KFE"}};
const std::array<int,12> ids{{2,0,1,5,3,4,8,6,7,11,9,10}};
class Preview {
 public:
  Preview() : privateNh_("~") {
    bool confirm=false;
    privateNh_.param("confirm_reference_pair",confirm,false);
    if (!confirm) throw std::runtime_error("Set confirm_reference_pair only after verifying rotor capture and approximate URDF pose refer to the same physical pose");
    std::string path;
    if (!privateNh_.getParam("rotor_calibration_file",path) || path.empty()) throw std::runtime_error("missing rotor calibration path");
    boost::property_tree::ptree config;
    boost::property_tree::read_json(path,config);
    if (config.get<std::string>("motor_type")!="GO-M8010-6") throw std::runtime_error("wrong rotor calibration motor type");
    std::string referenceCapture;
    if (!privateNh_.getParam("rotor_capture_timestamp_utc", referenceCapture) || referenceCapture.empty() ||
        referenceCapture != config.get<std::string>("timestamp_utc"))
      throw std::runtime_error("reference pose is not bound to this rotor capture; re-confirm the same physical pose");
    for (size_t i=0;i<names.size();++i) {
      int count=0;
      double rotorZero=0, jointZero=0;
      int direction=0;
      for (const auto& entry:config.get_child("motors")) {
        const auto& motor=entry.second;
        if (motor.get<std::string>("joint")==names[i] && motor.get<int>("id")==ids[i] &&
            motor.get<int>("channel")==static_cast<int>(i/3)) {
          rotorZero=motor.get<double>("rotor_zero_rad"); ++count;
        }
      }
      const std::string key="joints/"+names[i]+"/";
      if (count!=1 || !privateNh_.getParam(key+"joint_angle_at_capture_rad",jointZero) ||
          !privateNh_.getParam(key+"rotor_to_urdf_sign",direction))
        throw std::runtime_error("missing or duplicated mapping: "+names[i]);
      mapping_[i].reset(new colt_motor_hw::JointMapping(rotorZero,jointZero,direction,6.33));
    }
    publisher_=nh_.advertise<sensor_msgs::JointState>("/colt/joint_states_preview",1);
    subscriber_=nh_.subscribe("/colt/motor_rotor_states",1,&Preview::callback,this,ros::TransportHints().tcpNoDelay());
    ROS_WARN("Approximate URDF preview only: not a controller input; reference pose and axis signs require physical verification.");
  }
 private:
  void callback(const sensor_msgs::JointState::ConstPtr& input) {
    if (input->header.stamp.isZero() || (ros::Time::now()-input->header.stamp).toSec()>0.1 ||
        (input->header.stamp-ros::Time::now()).toSec()>0.05 || input->name.size()!=12 ||
        input->position.size()!=12 || input->velocity.size()!=12 || input->effort.size()!=12) {
      ROS_ERROR_THROTTLE(1,"Invalid or stale rotor feedback; preview not published."); return;
    }
    std::map<std::string,size_t> index;
    for (size_t j=0;j<input->name.size();++j)
      if (!index.emplace(input->name[j],j).second) { ROS_ERROR_THROTTLE(1,"Duplicate motor name"); return; }
    sensor_msgs::JointState out;
    out.header=input->header;
    for (size_t i=0;i<names.size();++i) {
      auto found=index.find(names[i]);
      if (found==index.end()) { ROS_ERROR_THROTTLE(1,"Missing motor name"); return; }
      const auto j=found->second;
      if (!std::isfinite(input->position[j]) || !std::isfinite(input->velocity[j]) || !std::isfinite(input->effort[j])) {
        ROS_ERROR_THROTTLE(1,"Non-finite rotor feedback"); return;
      }
      out.name.push_back(names[i]);
      out.position.push_back(mapping_[i]->jointPosition(input->position[j]));
      out.velocity.push_back(mapping_[i]->jointVelocity(input->velocity[j]));
      out.effort.push_back(mapping_[i]->estimatedJointTorque(input->effort[j]));
    }
    publisher_.publish(out);
  }
  ros::NodeHandle nh_,privateNh_;
  ros::Publisher publisher_;
  ros::Subscriber subscriber_;
  std::array<std::unique_ptr<colt_motor_hw::JointMapping>,12> mapping_;
};
}
int main(int argc,char** argv) {
  ros::init(argc,argv,"colt_joint_preview");
  try { Preview node; ros::spin(); }
  catch (const std::exception& error) { ROS_FATAL_STREAM("Joint preview: " << error.what()); return 1; }
  return 0;
}
