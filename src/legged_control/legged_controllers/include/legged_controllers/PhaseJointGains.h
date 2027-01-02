#pragma once

#include <cstddef>
#include <ocs2_legged_robot/gait/MotionPhaseDefinition.h>

namespace legged {
struct PhaseJointGains {
  double kp;
  double kd;
};

// The configured final_rc trot alternates exactly these diagonal support modes.
// Other modes use the stance gains, preserving legacy behavior by default.
inline PhaseJointGains jointGainsForMode(std::size_t mode, PhaseJointGains stance, PhaseJointGains trot) {
  return mode == ocs2::legged_robot::ModeNumber::LF_RH || mode == ocs2::legged_robot::ModeNumber::RF_LH
             ? trot : stance;
}
}  // namespace legged
