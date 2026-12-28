#pragma once

#include <unitreeMotor/unitreeMotor.h>
#include <string>
#include <vector>

namespace colt {
constexpr MotorType motorType = MotorType::GO_M8010_6;
struct Joint {
  std::string name, port;
  int id = 0, direction = 1;
  double externalReduction = 1.0;
};
struct Setpoint {
  double q = 0, dq = 0, tau = 0, kp = 0, kd = 0;
};
struct Feedback {
  double q = 0, dq = 0, tau = 0;
  int mode = 0, temperature = 0, error = 0;
};
std::vector<Joint> loadMap(const std::string& path);
double gearRatio();
double gearRatio(const Joint& joint);
MotorCmd command(const Joint& joint, const Setpoint& output, bool foc);
Feedback feedback(const Joint& joint, const MotorData& data);
double blend(double fraction);
double blendRate(double fraction, double duration);
double envelope(double elapsed, double duration, double ramp);
void checkReply(const Joint& joint, const MotorData& data, int expectedMode);
}  // namespace colt
