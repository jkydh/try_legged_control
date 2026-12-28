#include "control.hpp"
#include <algorithm>
#include <cmath>
#include <cstring>
#include <fstream>
#include <set>
#include <sstream>
#include <stdexcept>

namespace colt {
namespace {
std::string trim(const std::string& value) {
  const auto first = value.find_first_not_of(" \t\r\n");
  return first == std::string::npos ? "" : value.substr(first, value.find_last_not_of(" \t\r\n") - first + 1);
}
int integer(const std::string& value) {
  size_t end;
  int result = std::stoi(value, &end);
  if (end != value.size()) throw std::invalid_argument("Invalid integer: " + value);
  return result;
}
}  // namespace
std::vector<Joint> loadMap(const std::string& path) {
  std::ifstream file(path);
  if (!file) throw std::runtime_error("Cannot read motor map: " + path);
  std::vector<Joint> result;
  std::set<std::string> names;
  std::set<std::pair<std::string, int>> addresses;
  std::string line;
  while (std::getline(file, line)) {
    line = trim(line);
    if (line.empty() || line[0] == '#') continue;
    std::vector<std::string> fields;
    std::istringstream stream(line);
    std::string field;
    while (std::getline(stream, field, ',')) fields.push_back(trim(field));
    if (fields.size() != 4 && fields.size() != 5)
      throw std::runtime_error("Motor map needs name,port,id,direction[,external_reduction]: " + line);
    Joint joint{fields[0], fields[1], integer(fields[2]), integer(fields[3])};
    if (fields.size() == 5) {
      size_t end;
      joint.externalReduction = std::stod(fields[4], &end);
      if (end != fields[4].size()) throw std::runtime_error("Invalid external reduction: " + line);
    }
    if (joint.name.empty() || joint.port.empty() || joint.port[0] != '/' || joint.id < 0 || joint.id > 14 ||
        !std::isfinite(joint.externalReduction) || joint.externalReduction <= 0.0 ||
        !std::isfinite(joint.externalReduction * gearRatio()) ||
        (joint.direction != 1 && joint.direction != -1) || !names.insert(joint.name).second ||
        !addresses.insert({joint.port, joint.id}).second) {
      throw std::runtime_error("Invalid/duplicate joint or bus address: " + line);
    }
    result.push_back(joint);
  }
  if (result.empty()) throw std::runtime_error("Motor map is empty");
  return result;
}
double gearRatio() { return queryGearRatio(motorType); }
double gearRatio(const Joint& joint) {
  const double ratio = gearRatio() * joint.externalReduction;
  if (!std::isfinite(ratio) || ratio <= 0.0) throw std::runtime_error("Invalid total gear ratio");
  return ratio;
}
MotorCmd command(const Joint& joint, const Setpoint& output, bool foc) {
  const double r = gearRatio(joint);
  for (double v : {output.q, output.dq, output.tau, output.kp, output.kd}) {
    if (!std::isfinite(v)) throw std::runtime_error("Nonfinite setpoint");
  }
  // SDK uses rotor radians / rad/s / Nm, and physical rotor gains.
  // Keep within GO SDK wire ranges (q uses turns scaled by 32768).
  if (output.kp < 0 || output.kd < 0 || output.kp / (r*r) > 25.599 || output.kd / (r*r) > 25.599 ||
      std::abs(output.q * r) > 400000 || std::abs(output.dq * r) > 800 || std::abs(output.tau / r) > 127) {
    throw std::runtime_error("Setpoint outside SDK representable range");
  }
  MotorCmd result;
  result.motorType = motorType;
  result.id = joint.id;
  result.mode = queryMotorMode(motorType, foc ? MotorMode::FOC : MotorMode::BRAKE);
  result.q = foc ? joint.direction * output.q * r : 0;
  result.dq = foc ? joint.direction * output.dq * r : 0;
  result.tau = foc ? joint.direction * output.tau / r : 0;
  result.kp = foc ? output.kp / (r*r) : 0;
  result.kd = foc ? output.kd / (r*r) : 0;
  // Upstream constructors are empty; initialize packed scratch/reserved bits.
  std::memset(result.get_motor_send_data(),0,sizeof(ControlData_t));
  return result;
}
Feedback feedback(const Joint& joint, const MotorData& data) {
  const double r = gearRatio(joint);
  return {joint.direction * data.q / r, joint.direction * data.dq / r,
          joint.direction * data.tau * r, data.mode, data.temp, data.merror};
}
void checkReply(const Joint& joint, const MotorData& data, int expectedMode) {
  if (!data.correct || data.motor_id != joint.id || data.mode != expectedMode ||
      !std::isfinite(data.q) || !std::isfinite(data.dq) || !std::isfinite(data.tau)) {
    throw std::runtime_error(joint.name + ": invalid reply (CRC/ID/mode/numeric data)");
  }
}
double blend(double fraction) {
  const double s = std::clamp(fraction, 0., 1.);
  return s*s*(3-2*s);
}
double blendRate(double fraction, double duration) {
  if (fraction <= 0 || fraction >= 1) return 0;
  return 6*fraction*(1-fraction)/duration;
}
double envelope(double elapsed, double duration, double ramp) {
  return blend(std::min(elapsed / ramp, (duration-elapsed) / ramp));
}
}  // namespace colt
