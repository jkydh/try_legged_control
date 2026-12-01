#pragma once
#include <algorithm>
#include <cmath>
#include <stdexcept>
namespace colt_motor_hw {
inline double limitShadowTorque(double requested, double limit) {
  if (!std::isfinite(requested) || !std::isfinite(limit) || limit <= 0. || limit > 20.)
    throw std::invalid_argument("invalid shadow torque or limit");
  return std::max(-limit,std::min(limit,requested));
}
}  // namespace colt_motor_hw
