#pragma once
#include <colt_motor_hw/JointMapping.h>
#include <boost/property_tree/json_parser.hpp>
#include <ros/ros.h>
#include <array>
#include <vector>

namespace colt_motor_hw {
const std::array<std::string,12> names{{"LF_HAA","LF_HFE","LF_KFE","LH_HAA","LH_HFE","LH_KFE",
                                       "RF_HAA","RF_HFE","RF_KFE","RH_HAA","RH_HFE","RH_KFE"}};
const std::array<int,12> ids{{2,0,1,5,3,4,8,6,7,11,9,10}};
inline std::vector<JointMapping> loadMappings(const ros::NodeHandle& params, double ratio) {
  std::vector<JointMapping> mappings;
  std::string path;
  if (!params.getParam("rotor_calibration_file",path) || path.empty()) throw std::runtime_error("missing rotor calibration path");
  boost::property_tree::ptree config;
  boost::property_tree::read_json(path,config);
  if (config.get<std::string>("motor_type")!="GO-M8010-6") throw std::runtime_error("wrong rotor calibration motor type");
  if (config.get_child("motors").size() != names.size()) throw std::runtime_error("Expected exactly twelve motor calibrations");
  std::string referenceCapture;
  bool requireExternalReduction = false;
  params.param("require_external_reduction", requireExternalReduction, false);
  if (!params.getParam("rotor_capture_timestamp_utc", referenceCapture) || referenceCapture.empty() ||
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
    if (count!=1 || !params.getParam(key+"joint_angle_at_capture_rad",jointZero) ||
        !params.getParam(key+"rotor_to_urdf_sign",direction))
      throw std::runtime_error("missing or duplicated mapping: "+names[i]);
    double externalReduction = 1.;
    if (!params.getParam(key+"external_reduction", externalReduction) && requireExternalReduction)
      throw std::runtime_error("missing external reduction: "+names[i]);
    if (!std::isfinite(externalReduction) || externalReduction < 1.)
      throw std::runtime_error("invalid external reduction: "+names[i]);
    if (requireExternalReduction && std::abs(externalReduction - (i%3 == 2 ? 2. : 1.)) > 1e-9)
      throw std::runtime_error("unexpected external reduction: "+names[i]);
    mappings.emplace_back(rotorZero,jointZero,direction,ratio*externalReduction);
  }
  return mappings;
}
}
