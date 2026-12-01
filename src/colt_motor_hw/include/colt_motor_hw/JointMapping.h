#pragma once
#include <cmath>
#include <stdexcept>

namespace colt_motor_hw {
// Maps SDK rotor-side values to URDF joint coordinates. axisSign is the
// verified rotor-to-URDF relationship, not merely the observed CCW sign.
class JointMapping {
 public:
  JointMapping(double rotorZero, double jointAtZero, int axisSign, double ratio)
      : rotorZero_(rotorZero), jointAtZero_(jointAtZero), sign_(axisSign), ratio_(ratio) {
    if (!std::isfinite(rotorZero_) || !std::isfinite(jointAtZero_) ||
        (sign_ != -1 && sign_ != 1) || !std::isfinite(ratio_) || ratio_ <= 0)
      throw std::invalid_argument("Invalid rotor-to-URDF joint calibration");
  }
  double jointPosition(double rotorPosition) const { return jointAtZero_ + sign_ * (rotorPosition - rotorZero_) / ratio_; }
  double jointVelocity(double rotorVelocity) const { return sign_ * rotorVelocity / ratio_; }
  // Ideal gearbox conversion: not an independently measured output torque.
  double estimatedJointTorque(double rotorTorque) const { return sign_ * rotorTorque * ratio_; }
  double rotorPosition(double jointPosition) const { return rotorZero_ + sign_ * (jointPosition - jointAtZero_) * ratio_; }
  double rotorVelocity(double jointVelocity) const { return sign_ * jointVelocity * ratio_; }
  double rotorFeedforward(double jointTorque) const { return sign_ * jointTorque / ratio_; }
  double rotorGain(double jointGain) const { return jointGain / (ratio_ * ratio_); }
 private:
  double rotorZero_, jointAtZero_;
  int sign_;
  double ratio_;
};
}  // namespace colt_motor_hw
