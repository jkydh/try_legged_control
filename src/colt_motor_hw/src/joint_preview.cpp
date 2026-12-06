#include <colt_motor_hw/ColtCalibration.h>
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
using colt_motor_hw::names;
class Preview {
 public:
  Preview() : privateNh_("~") {
    bool confirm=false;
    privateNh_.param("confirm_reference_pair",confirm,false);
    if (!confirm) throw std::runtime_error("Set confirm_reference_pair only after verifying rotor capture and URDF pose refer to the same physical pose");
    mapping_=colt_motor_hw::loadMappings(privateNh_,6.33);
    publisher_=nh_.advertise<sensor_msgs::JointState>("/colt/joint_states_preview",1);
    subscriber_=nh_.subscribe("/colt/motor_rotor_states",1,&Preview::callback,this,ros::TransportHints().tcpNoDelay());
    ROS_INFO_STREAM("URDF joint preview calibration status: " << privateNh_.param<std::string>("status", "unspecified"));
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
      out.position.push_back(mapping_[i].jointPosition(input->position[j]));
      out.velocity.push_back(mapping_[i].jointVelocity(input->velocity[j]));
      out.effort.push_back(mapping_[i].estimatedJointTorque(input->effort[j]));
    }
    publisher_.publish(out);
  }
  ros::NodeHandle nh_,privateNh_;
  ros::Publisher publisher_;
  ros::Subscriber subscriber_;
  std::vector<colt_motor_hw::JointMapping> mapping_;
};
}
int main(int argc,char** argv) {
  ros::init(argc,argv,"colt_joint_preview");
  try { Preview node; ros::spin(); }
  catch (const std::exception& error) { ROS_FATAL_STREAM("Joint preview: " << error.what()); return 1; }
  return 0;
}
