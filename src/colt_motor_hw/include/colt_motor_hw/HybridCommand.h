#pragma once
#include <colt_motor_hw/JointMapping.h>
#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace colt_motor_hw {
struct JointState { double q, dq; };
struct HybridCommand { double qDes, dqDes, kp, kd, feedforward; };
struct JointLimits { double lower, upper, positionTolerance, directionalMargin, maxOutputTorque; };
struct EvaluatedCommand {
  double requestedOutputTorque, limitedOutputTorque, rotorFeedforward;
  bool torqueLimited, outwardBlocked;
};

// Evaluates the complete host-side PD + feedforward request. This is a
// command limit, not a hardware torque limit or measured contact-force limit.
inline EvaluatedCommand evaluateHybridCommand(const JointMapping& mapping, const JointState& state,
                                               const HybridCommand& cmd, const JointLimits& limits) {
  const double values[] = {state.q,state.dq,cmd.qDes,cmd.dqDes,cmd.kp,cmd.kd,cmd.feedforward,
                           limits.lower,limits.upper,limits.positionTolerance,limits.directionalMargin,limits.maxOutputTorque};
  for (double value:values) if (!std::isfinite(value)) throw std::invalid_argument("non-finite command, state or limit");
  if (limits.lower >= limits.upper || limits.positionTolerance < 0 || limits.directionalMargin < 0 ||
      limits.directionalMargin * 2 >= limits.upper - limits.lower || limits.maxOutputTorque <= 0 || cmd.kp < 0 || cmd.kd < 0)
    throw std::invalid_argument("invalid joint limits or gains");
  if (state.q < limits.lower - limits.positionTolerance || state.q > limits.upper + limits.positionTolerance)
    throw std::out_of_range("measured position outside permitted tolerance");
  if (cmd.qDes < limits.lower || cmd.qDes > limits.upper)
    throw std::out_of_range("desired position outside joint limits");
  const double requested=cmd.kp*(cmd.qDes-state.q)+cmd.kd*(cmd.dqDes-state.dq)+cmd.feedforward;
  if (!std::isfinite(requested)) throw std::invalid_argument("non-finite requested torque");
  double limited=std::max(-limits.maxOutputTorque,std::min(limits.maxOutputTorque,requested));
  const bool torqueLimited=limited!=requested;
  const bool blocked=(state.q<=limits.lower+limits.directionalMargin && limited<0) ||
                     (state.q>=limits.upper-limits.directionalMargin && limited>0);
  if (blocked) limited=0;
  return {requested,limited,mapping.rotorFeedforward(limited),torqueLimited,blocked};
}
}  // namespace colt_motor_hw
