#pragma once

#include <Eigen/Core>
#include <Eigen/Geometry>
#include <algorithm>
#include <cmath>

namespace legged {
// Plan in the horizontal heading frame; output is relative to the nominal foot.
inline Eigen::Vector2d raibertOffset(const Eigen::Vector2d& nominal,
                                     const Eigen::Vector2d& measuredVelocity,
                                     const Eigen::Vector2d& requestedVelocity,
                                     double yawRate, double requestedYawRate,
                                     double halfStance, double feedbackTime,
                                     double maxX, double maxY, double maxYaw) {
  const double turn = std::max(-maxYaw, std::min(maxYaw,
      halfStance * yawRate + feedbackTime * (yawRate - requestedYawRate)));
  const Eigen::Vector2d rotated(std::cos(turn) * nominal.x() - std::sin(turn) * nominal.y(),
                                std::sin(turn) * nominal.x() + std::cos(turn) * nominal.y());
  Eigen::Vector2d offset = halfStance * measuredVelocity +
      feedbackTime * (measuredVelocity - requestedVelocity) + rotated - nominal;
  offset.x() = std::max(-maxX, std::min(maxX, offset.x()));
  offset.y() = std::max(-maxY, std::min(maxY, offset.y()));
  return offset;
}

inline double raibertSmooth(double u) {
  u = std::max(0., std::min(1., u));
  return u * u * u * (10. + u * (-15. + 6. * u));
}
inline double raibertSmoothDerivative(double u) {
  if (u <= 0. || u >= 1.) return 0.;
  return 30. * u * u * (1. - u) * (1. - u);
}
}  // namespace legged
